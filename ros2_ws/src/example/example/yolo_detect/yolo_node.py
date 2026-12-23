import cv2
import os
os.environ["OV_CPU_DISABLE_WEIGHTS_CACHE"] = "1"
import time
import math
import queue
import rclpy
import signal
import threading
import yaml
import numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from interfaces.msg import ObjectInfo, ObjectsInfo
from ultralytics import YOLO

MODELS_ROOTS = [
    os.path.join(os.path.dirname(os.path.realpath(__file__)), 'models'),
    '/home/ubuntu/ros2_ws/src/example/example/yolo_detect/models',
]

def find_model_dir(model_name):
    candidates = []
    if os.path.isdir(model_name):
        candidates.append(model_name)
    for models_root in MODELS_ROOTS:
        candidates.extend([
            os.path.join(models_root, '26', f'{model_name}_openvino_model'),
            os.path.join(models_root, 'v11', f'{model_name}_openvino_model'),
            os.path.join(models_root, '26', model_name),
            os.path.join(models_root, 'v11', model_name),
        ])

    for candidate in candidates:
        if os.path.isdir(candidate):
            return candidate

    for models_root in MODELS_ROOTS:
        if not os.path.isdir(models_root):
            continue
        for root, dirs, _ in os.walk(models_root):
            for dirname in dirs:
                if dirname in (model_name, f'{model_name}_openvino_model'):
                    return os.path.join(root, dirname)
    search_paths = ', '.join(path for path in MODELS_ROOTS if os.path.isdir(path))
    raise FileNotFoundError(
        f'YOLO model directory not found for model_name="{model_name}". Searched: {search_paths}')

def read_model_metadata(model_dir):
    metadata_path = os.path.join(model_dir, 'metadata.yaml')
    if not os.path.exists(metadata_path):
        return {}, 'detect', 320

    with open(metadata_path, 'r') as f:
        metadata = yaml.safe_load(f) or {}

    names = metadata.get('names', {})
    if isinstance(names, dict):
        classes = [str(names[key]) for key in sorted(names, key=lambda x: int(x))]
    elif isinstance(names, list):
        classes = [str(name) for name in names]
    else:
        classes = []

    task = str(metadata.get('task', 'detect'))
    imgsz = metadata.get('imgsz', 320)
    if isinstance(imgsz, (list, tuple)):
        model_size = int(imgsz[0])
    else:
        model_size = int(imgsz)

    return classes, task, model_size

class Colors:
    def __init__(self):
        hex_colors = ('FF3838', 'FF9D97', 'FF701F', 'FFB21D', 'CFD231', '48F90A', '92CC17', '3DDB86', '1A9334', '00D4BB',
                      '2C99A8', '00C2FF', '344593', '6473FF', '0018EC', '8438FF', '520085', 'CB38FF', 'FF95C8', 'FF37C7')
        self.palette = [self.hex2rgb('#' + c) for c in hex_colors]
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

class yoloNode(Node):
    def __init__(self, name):
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))
        
        def get_param(p_name, default):
            if not self.has_parameter(p_name):
                self.declare_parameter(p_name, default)
            return self.get_parameter(p_name).value

        self.start = bool(get_param('start', False))
        self.conf = float(get_param('conf', 0.5))
        self.display = bool(get_param('display', False))
        self.model_name = get_param('model', 'best_traffic_26')
        self.image_topic = 'usb_cam/image_raw'
        model_path = find_model_dir(self.model_name)
        metadata_classes, metadata_task, metadata_model_size = read_model_metadata(model_path)
        self.classes = get_param('classes', metadata_classes or ['object'])
        self.task = str(get_param('task', metadata_task))
        self.model_size = int(get_param('model_size', 0) or 0)
        if self.model_size <= 0:
            self.model_size = metadata_model_size

        self.running = True

        self.prev_time = time.time()
        self.bridge = CvBridge()
        self.image_queue = queue.Queue(maxsize=2)

        signal.signal(signal.SIGINT, self.shutdown)
        self.get_logger().info(f"self.model_size:{self.model_size}")
        self.get_logger().info(f"model:{self.model_name}, task:{self.task}, classes:{len(self.classes)}")

        self.model = YOLO(model_path, task=self.task)

        self.create_service(Trigger, '~/start', self.start_srv_callback)
        self.create_service(Trigger, '~/stop', self.stop_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)

        self.image_sub = self.create_subscription(Image, self.image_topic, self.image_callback, 10)
        self.object_pub = self.create_publisher(ObjectsInfo, '~/object_detect', 1)
        self.result_image_pub = self.create_publisher(Image, '~/image_result', 1)
        
        threading.Thread(target=self.image_proc, daemon=True).start()
        self.get_logger().info(f"YOLO Node [Task:{self.task}] started")

    def get_node_state(self, request, response):
        response.success = True
        return response

    def start_srv_callback(self, request, response):
        self.start = True
        response.success = True
        response.message = 'YOLO detection started'
        self.get_logger().info(response.message)
        return response

    def stop_srv_callback(self, request, response):
        self.start = False
        response.success = True
        response.message = 'YOLO detection stopped'
        self.get_logger().info(response.message)
        return response

    def image_callback(self, ros_image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
            if self.image_queue.full(): self.image_queue.get()
            self.image_queue.put(cv_image)
        except Exception: pass
   
    def shutdown(self, signum, frame):
        self.running = False

    def image_proc(self):
        while self.running:
            try:
                img = self.image_queue.get(timeout=1)
            except queue.Empty: continue

            if not self.start:
                self.result_image_pub.publish(self.bridge.cv2_to_imgmsg(img, "bgr8"))
                continue

            try:

                results = self.model(img, device="CPU", imgsz=self.model_size, conf=self.conf, iou=0.45, verbose=False)

                objects_info = []
                annotated_frame = img.copy()

                for r in results:
                    annotated_frame = r.plot()

                    if self.task == 'obb' and r.obb is not None:
                        for i in range(len(r.obb.cls)):
                            obj = ObjectInfo()
                            cls_id = int(r.obb.cls[i])
                            obj.class_name = self.classes[cls_id] if cls_id < len(self.classes) else str(cls_id)
                            
                            data = r.obb.xywhr[i].cpu().numpy()
                            cx, cy, w, h, rotation = data[0], data[1], data[2], data[3], data[4]

                            obj.box = [int(cx), int(cy), int(cx), int(cy)]
                            
                            set_optional_msg_field(obj, 'angle', int(math.degrees(rotation)))
                            obj.score = float(r.obb.conf[i])
                            obj.width, obj.height = int(w), int(h)
                            objects_info.append(obj)

                    elif r.boxes is not None:
                        for i in range(len(r.boxes.cls)):
                            obj = ObjectInfo()
                            cls_id = int(r.boxes.cls[i])
                            obj.class_name = self.classes[cls_id] if cls_id < len(self.classes) else str(cls_id)
                            
                            box = r.boxes.xyxy[i].cpu().numpy()
                            obj.box = [int(box[0]), int(box[1]), int(box[2]), int(box[3])]
                            
                            set_optional_msg_field(obj, 'angle', 0)
                            obj.score = float(r.boxes.conf[i])
                            obj.width = int(box[2] - box[0])
                            obj.height = int(box[3] - box[1])
                            objects_info.append(obj)

                msg = ObjectsInfo()
                msg.objects = objects_info
                self.object_pub.publish(msg)

                now = time.time()
                fps_val = 1.0 / (now - self.prev_time) if (now - self.prev_time) > 0 else 0
                self.prev_time = now
                cv2.putText(annotated_frame, f"FPS: {fps_val:.2f}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                
                if self.display:
                    cv2.imshow("yolo_detect_node", annotated_frame)
                    if cv2.waitKey(1) == 27: break
                
                self.result_image_pub.publish(self.bridge.cv2_to_imgmsg(annotated_frame, "bgr8"))

            except Exception as e:
                self.get_logger().error(f"Detection Error: {e}")

def main():
    rclpy.init()
    node = yoloNode('yolo')
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
