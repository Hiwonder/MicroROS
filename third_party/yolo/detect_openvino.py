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

os.environ["OV_CPU_DISABLE_WEIGHTS_CACHE"] = "1"

class YoloDetectionNode(Node):
    def __init__(self):
        super().__init__('yolo_detection_node')
        self.model_size = 320
        self.conf_threshold = 0.6
        
        # 1. Load model (加载模型)
        model_path = f"{self.model_size}_size/best_traffic_26_openvino_model/"
        self.ov_model = YOLOModel(model_path, task="detect")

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
        self.window_size = 10  # Window size, larger value smoother but more delay (窗口大小，值越大越平滑但延迟感越强)
        
        self.get_logger().info("Openvino Detect")

    def image_callback(self, msg):
        try:
            # Convert image (转换图像)
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Could not convert image: {e}")
            return

        # --- Core Inference (核心推理) ---
        # Note: We get the start time of this frame here (注意：这里我们拿到了这一帧的起始时间)
        start_inference = time.time()
        
        results = self.ov_model(
            frame, 
            device="CPU", 
            stream=True, 
            imgsz=self.model_size, 
            conf=self.conf_threshold, 
            iou=0.45,
            verbose=False
        )

        # Convert generator to list to ensure inference completes (将生成器转为列表，确保推理完成)
        results_list = list(results)
        
        # --- FPS calculation outside the loop (FPS 计算放在循环外) ---
        current_time = time.time()
        # Calculate total time from when last frame finished processing to when this frame finished processing (计算从上一帧处理完到这一帧处理完的总耗时)
        time_delta = current_time - self.last_finish_time
        self.last_finish_time = current_time
        
        if time_delta > 0:
            current_fps = 1.0 / time_delta
            # Exponential Moving Average for stable values (指数移动平均，让数值更稳)
            self.fps_avg = (self.fps_avg * (self.window_size - 1) + current_fps) / self.window_size
        
        # Draw bounding boxes (绘制检测框)
        annotated_frame = frame.copy()
        for r in results_list:
            # This plot will draw all detected boxes (这里的 plot 会绘制所有检测到的 box)
            annotated_frame = r.plot()

        # --- Draw FPS after all loops end (在所有循环结束后，统一绘制 FPS) ---
        cv2.putText(annotated_frame, f"FPS: {self.fps_avg:.1f}", (10, 30), 
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2, cv2.LINE_AA)
        
        # Show result (显示结果)
        cv2.imshow("YOLO26 Optimized (ROS2)", annotated_frame)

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