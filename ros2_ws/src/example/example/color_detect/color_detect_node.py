import os
import cv2
import time
import queue
import rclpy
import threading
import numpy as np
import sdk.fps as fps
import sdk.common as common
from rclpy.node import Node
from cv_bridge import CvBridge
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from interfaces.msg import ColorInfo, ColorsInfo
from interfaces.srv import SetColorDetectParam, SetCircleROI, SetLineROI


def _qvga():
    try:
        width = int(os.environ.get('MICROROS_CAMERA_WIDTH', '640'))
        height = int(os.environ.get('MICROROS_CAMERA_HEIGHT', '480'))
    except ValueError:
        return False
    return width == 320 and height == 240


def _half_seq(value):
    if hasattr(value, 'value'):
        value = value.value
    items = list(value)
    out = []
    for i, item in enumerate(items):
        number = float(item)
        if i == len(items) - 1 and number < 2:
            out.append(item)
        else:
            out.append(int(number / 2))
    return out


class ColorDetectNode(Node):
    def __init__(self, name):
        rclpy.init()
        super().__init__(name, allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True, namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.name = name
        self.image = None
        self.running = True
        # 默认圆形检测红/绿/蓝，启动即可用，无需再调 set_param
        self.target_colors = ['red', 'green', 'blue']
        self.detect_type = {c: 'circle' for c in self.target_colors}
        self.weight_sum = 1.0
        self.camera_type = 'Mono'

        self.image_queue = queue.Queue(maxsize=2)
        self.fps = fps.FPS()
        self.lab_data = common.get_yaml_data("/home/ubuntu/software/lab_tool/lab_config.yaml")
        
        self.bridge = CvBridge()

        line_roi = self.get_parameters_by_prefix('roi_line')
        self.line_roi = {'roi_up': line_roi['roi_up'], 'roi_center': line_roi['roi_center'], 'roi_down': line_roi['roi_down']}
        circle_roi = self.get_parameters_by_prefix('roi_circle')
        self.circle_roi = {'x_min': circle_roi['x_min'].value, 'x_max': circle_roi['x_max'].value, 'y_min': circle_roi['y_min'].value, 'y_max': circle_roi['y_max'].value}
        rect_roi = self.get_parameters_by_prefix('roi_rect')
        self.rect_roi = {'x_min': rect_roi['x_min'].value, 'x_max': rect_roi['x_max'].value, 'y_min': rect_roi['y_min'].value, 'y_max': rect_roi['y_max'].value}
        if _qvga():
            for key in self.line_roi:
                self.line_roi[key] = _half_seq(self.line_roi[key])
            for key in self.circle_roi:
                self.circle_roi[key] = int(self.circle_roi[key] / 2)
            for key in self.rect_roi:
                self.rect_roi[key] = int(self.rect_roi[key] / 2)
        self.display = self.get_parameter('enable_display').value
        self.enable_roi_display = self.get_parameter('enable_roi_display').value

        self.image_sub = self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        self.info_publisher = self.create_publisher(ColorsInfo, '~/color_info', 1)
        self.result_publisher = self.create_publisher(Image, '~/image_result', 1)

        self.create_service(Trigger, '~/start', self.start_srv_callback)
        self.create_service(Trigger, '~/stop', self.stop_srv_callback)
        self.create_service(SetColorDetectParam, '~/set_param', self.set_param_srv_callback)
        self.create_service(SetLineROI, '~/set_line_roi', self.set_line_roi_srv)
        self.create_service(SetCircleROI, '~/set_circle_roi', self.set_circle_roi_srv)
        self.create_service(SetCircleROI, '~/set_rect_roi', self.set_rect_roi_srv)

        threading.Thread(target=self.main, daemon=True).start()
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def start_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "start")
        if self.image_sub is None:
            self.image_sub = self.create_subscription(Image, 'usb_cam/image_raw', self.image_callback, 1)
        response.success = True
        response.message = "Start succeeded"
        return response

    def stop_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "stop")
        if self.image_sub is not None:
            self.image_sub.unregister()
            self.image_sub = None
        response.success = True
        response.message = "Stop succeeded"
        return response

    def set_circle_roi_srv(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_circle_roi")
        self.circle_roi['x_min'] = request.data.x_min
        self.circle_roi['x_max'] = request.data.x_max
        self.circle_roi['y_min'] = request.data.y_min
        self.circle_roi['y_max'] = request.data.y_max
        response.success = True
        response.message = "Circle ROI set successfully"
        return response

    def set_rect_roi_srv(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_rect_roi")
        self.rect_roi['x_min'] = request.data.x_min
        self.rect_roi['x_max'] = request.data.x_max
        self.rect_roi['y_min'] = request.data.y_min
        self.rect_roi['y_max'] = request.data.y_max
        response.success = True
        response.message = "Rectangle ROI set successfully"
        return response

    def set_line_roi_srv(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_line_roi")
        roi_up = request.data.roi_up
        roi_center = request.data.roi_center
        roi_down = request.data.roi_down
        self.line_roi['roi_up'] = [roi_up.y_min, roi_up.y_max, roi_up.x_min, roi_up.x_max, roi_up.scale]
        self.line_roi['roi_center'] = [roi_center.y_min, roi_center.y_max, roi_center.x_min, roi_center.x_max, roi_center.scale]
        self.line_roi['roi_down'] = [roi_down.y_min, roi_down.y_max, roi_down.x_min, roi_down.x_max, roi_down.scale]
        response.success = True
        response.message = "Line ROI set successfully"
        return response

    def set_param_srv_callback(self, request, response):
        self.get_logger().info('\033[1;32m%s\033[0m' % "set_param")
        if len(request.data) == 1:
            self.target_colors = [request.data[0].color_name, ]
            self.detect_type[request.data[0].color_name] = request.data[0].detect_type
        else:
            self.target_colors = []
            for i in request.data:
                self.get_logger().info('\033[1;32m%s\033[0m' % str([i.color_name, i.detect_type]))
                self.target_colors.append(i.color_name)
                self.detect_type[i.color_name] = i.detect_type
        response.success = True
        response.message = "Parameters set successfully"
        return response

    def main(self):
        while self.running:
            t1 = time.time()
            try:
                image = self.image_queue.get(block=True, timeout=1)
            except queue.Empty:
                if not self.running:
                    break
                else:
                    continue
            result_image = image.copy()
            h, w = image.shape[:2]
            img_lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)
            img_blur = cv2.GaussianBlur(img_lab, (3, 3), 3)

            centroid_sum = 0
            line_color = None
            colors_info = ColorsInfo()
            color_info_list = []

            for i in self.target_colors:
                if i == '' or i not in self.lab_data['lab'][self.camera_type]:
                    continue
                draw_color = common.range_rgb.get(i, (0, 255, 255))
                if self.detect_type[i] == 'line':
                    line_color = i
                    for roi in self.line_roi:
                        roi_value = self.line_roi[roi]
                        blob = img_blur[roi_value[0]:roi_value[1], roi_value[2]:roi_value[3]]
                        mask = cv2.inRange(blob, tuple(self.lab_data['lab'][self.camera_type][i]['min']), tuple(self.lab_data['lab'][self.camera_type][i]['max']))
                        eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
                        dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
                        contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
                        max_contour_area = common.get_area_max_contour(contours, 0)[0]
                        if max_contour_area is not None:
                            rect = cv2.minAreaRect(max_contour_area)
                            box = np.intp(cv2.boxPoints(rect))
                            for j in range(4):
                                box[j, 1] = box[j, 1] + roi_value[0]
                            cv2.drawContours(result_image, [box], -1, draw_color, 2)

                            pt1_x, pt1_y = box[0, 0], box[0, 1]
                            pt3_x, pt3_y = box[2, 0], box[2, 1]

                            line_center_x, line_center_y = (pt1_x + pt3_x) / 2, (pt1_y + pt3_y) / 2

                            cv2.circle(result_image, (int(line_center_x), int(line_center_y)), 5, draw_color, -1)
                            centroid_sum += line_center_x * roi_value[-1]
                elif self.detect_type[i] == 'rect':
                    if self.enable_roi_display:
                        cv2.rectangle(result_image, (self.rect_roi['x_min'], self.rect_roi['y_min']), (self.rect_roi['x_max'], self.rect_roi['y_max']), (0, 255, 255), 1)
                    blob = img_blur[self.rect_roi['y_min']:self.rect_roi['y_max'], self.rect_roi['x_min']:self.rect_roi['x_max']]
                    mask = cv2.inRange(blob, tuple(self.lab_data['lab'][self.camera_type][i]['min']), tuple(self.lab_data['lab'][self.camera_type][i]['max']))
                    eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
                    dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
                    contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
                    max_contour_area = common.get_area_max_contour(contours, 50)[0]
                    if max_contour_area is not None:
                        rect = cv2.minAreaRect(max_contour_area)
                        box = np.intp(cv2.boxPoints(rect))
                        for j in range(4):
                            box[j, 0] = box[j, 0] + self.rect_roi['x_min']
                            box[j, 1] = box[j, 1] + self.rect_roi['y_min']
                        cv2.drawContours(result_image, [box], -1, draw_color, 2)

                        pt1_x, pt1_y = box[0, 0], box[0, 1]
                        pt3_x, pt3_y = box[2, 0], box[2, 1]
                        x, y = int((pt1_x + pt3_x) / 2), int((pt1_y + pt3_y) / 2)

                        color_info = ColorInfo()
                        color_info.width = w
                        color_info.height = h
                        color_info.color = i
                        color_info.x = x
                        color_info.y = y
                        color_info.angle = int(rect[2])
                        color_info_list.append(color_info)
                else:
                    # circle（默认）
                    if self.enable_roi_display:
                        cv2.rectangle(result_image, (self.circle_roi['x_min'], self.circle_roi['y_min']), (self.circle_roi['x_max'], self.circle_roi['y_max']), (0, 255, 255), 1)
                    blob = img_blur[self.circle_roi['y_min']:self.circle_roi['y_max'], self.circle_roi['x_min']:self.circle_roi['x_max']]
                    mask = cv2.inRange(blob, tuple(self.lab_data['lab'][self.camera_type][i]['min']), tuple(self.lab_data['lab'][self.camera_type][i]['max']))
                    eroded = cv2.erode(mask, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
                    dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
                    contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_TC89_L1)[-2]
                    max_contour_area = common.get_area_max_contour(contours, 50)[0]
                    if max_contour_area is not None:
                        ((x, y), radius) = cv2.minEnclosingCircle(max_contour_area)
                        x = int(x) + self.circle_roi['x_min']
                        y = int(y) + self.circle_roi['y_min']
                        radius = int(radius)
                        if radius > 10:
                            cv2.circle(result_image, (x, y), radius, draw_color, 2)
                            cv2.putText(result_image, i, (x - radius, max(y - radius - 8, 0)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, draw_color, 2)

                            color_info = ColorInfo()
                            color_info.width = w
                            color_info.height = h
                            color_info.color = i
                            color_info.x = x
                            color_info.y = y
                            color_info.radius = radius
                            color_info_list.append(color_info)

            center_pos = centroid_sum / self.weight_sum
            if line_color is not None and int(center_pos) != 0:
                color_info = ColorInfo()
                color_info.width = w
                color_info.height = h
                color_info.color = line_color
                color_info.x = int(center_pos)
                color_info.y = h - 50
                color_info_list.append(color_info)
            colors_info.data = color_info_list
            self.info_publisher.publish(colors_info)
            self.fps.update()
            if self.display:
                cv2.imshow("result", result_image)
                cv2.waitKey(1)
            self.result_publisher.publish(self.bridge.cv2_to_imgmsg(result_image, "bgr8"))
            t2 = time.time()
            t = t2 - t1
            if t < 0.03:
                time.sleep(0.03 - t)

    def image_callback(self, ros_image):
        cv_image = self.bridge.imgmsg_to_cv2(ros_image, "bgr8")
        bgr_image = np.array(cv_image, dtype=np.uint8)
        if self.image_queue.full():

            self.image_queue.get()

        self.image_queue.put(bgr_image)

def main():
    node = ColorDetectNode('color_detect')
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
