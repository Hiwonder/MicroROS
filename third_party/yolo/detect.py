#!/usr/bin/python3
#coding=utf8

import os
import cv2
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO as YOLOModel

class YoloDetectionNode(Node):
    def __init__(self):
        super().__init__('yolo_detection_node')
        self.model_size = 320
        self.conf_threshold = 0.6
        
        # 1. Load native PyTorch model (加载原生 .pt 模型)
        # 请确保该目录下存在 best_traffic_26.pt 文件
        model_path = f"best_traffic_26.pt"
        self.pt_model = YOLOModel(model_path, task="detect")

        self.bridge = CvBridge()

        # 2. Subscribe to topic (订阅话题)
        self.subscription = self.create_subscription(
            Image,
            '/usb_cam/image_raw',
            self.image_callback,
            10
        )

        # Variables for FPS smoothing (FPS 平滑处理相关的变量)
        self.fps_avg = 0
        self.last_finish_time = time.time()
        self.window_size = 10  # Window size (窗口大小)
        
        self.get_logger().info(f"YOLO Detect")

    def image_callback(self, msg):
        try:
            # Convert image (转换图像)
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Could not convert image: {e}")
            return

        # --- Core Inference (核心推理) ---
        results = self.pt_model(
            frame, 
            device="CPU", # 如果有GPU可以改为 "0"
            stream=True, 
            imgsz=self.model_size, 
            conf=self.conf_threshold, 
            iou=0.45,
            verbose=False
        )

        # Convert generator to list to ensure inference completes (将生成器转为列表)
        results_list = list(results)
        
        # --- FPS calculation outside the loop (FPS 计算放在循环外) ---
        current_time = time.time()
        time_delta = current_time - self.last_finish_time
        self.last_finish_time = current_time
        
        if time_delta > 0:
            current_fps = 1.0 / time_delta
            # Exponential Moving Average (指数移动平均)
            self.fps_avg = (self.fps_avg * (self.window_size - 1) + current_fps) / self.window_size
        
        # Draw bounding boxes (绘制检测框)
        annotated_frame = frame.copy()
        for r in results_list:
            annotated_frame = r.plot()

        # --- Draw FPS (绘制 FPS) ---
        cv2.putText(annotated_frame, f"FPS: {self.fps_avg:.1f}", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)
        
        # Show result (显示结果)
        cv2.imshow("YOLO26 PT (ROS2)", annotated_frame)

        # Handle exit (处理退出)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()