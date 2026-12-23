import os
import cv2
import time
import argparse
from ultralytics import YOLO

os.environ["OV_CPU_DISABLE_WEIGHTS_CACHE"] = "1"


def main(opt):
    # 1. 加载模型
    ov_model = YOLO(f"{opt.model_path}", task="detect")

    cap = cv2.VideoCapture(0)
    # 尝试提高摄像头采集帧率
    cap.set(cv2.CAP_PROP_FPS, 30) 

    prev_time = 0

    while True:
        ret, frame = cap.read()
        if not ret:
            break

        # 2. 核心优化：指定 imgsz=320 降低计算量
        # 3. 增加 augment=False, persist=False 减少额外开销
        results = ov_model(frame, device="CPU", stream=True, imgsz=(opt.img), verbose=False)

        for r in results:
            # 仅在需要显示时才绘图
            annotated_frame = r.plot()
            
            # 计算并显示 FPS
            current_time = time.time()
            fps = 1 / (current_time - prev_time) if (current_time - prev_time) > 0 else 0
            prev_time = current_time

            cv2.putText(annotated_frame, f"FPS: {int(fps)}", (10, 25), 
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1, cv2.LINE_AA)
            
            cv2.imshow("YOLOv26 Optimized", annotated_frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--img', nargs='+',type=int, default=(320, 320), help='Input image size')
    parser.add_argument('--model_path', type=str, default='official/yolo26n_openvino_model/', help='Path to OpenVINO model')

    opt = parser.parse_args()
    main(opt)
