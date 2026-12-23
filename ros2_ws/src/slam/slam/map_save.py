#!/usr/bin/env python3
# encoding: utf-8

import os
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from slam_toolbox.srv import SaveMap

DEFAULT_MAP_DIR = '/home/ubuntu/ros2_ws/src/slam/maps'
DEFAULT_MAP_NAME = 'map_01'


class MapSaveNode(Node):
    def __init__(self, name):
        rclpy.init()
        # 命名空间由 launch PushRosNamespace / __ns 注入，这里只用相对服务名
        super().__init__(name)
        self.declare_parameter('map_dir', DEFAULT_MAP_DIR)
        self.declare_parameter('map_name', DEFAULT_MAP_NAME)
        self.map_dir = self.get_parameter('map_dir').get_parameter_value().string_value
        self.map_name = self.get_parameter('map_name').get_parameter_value().string_value

        # 相对名 → /{ns}/slam_toolbox/save_map（无 ns 时为 /slam_toolbox/save_map）
        self.create_service(SaveMap, 'slam_toolbox/save_map', self.save_srv_callback)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info(
            '\033[1;32m%s\033[0m' %
            ('map_save ready: dir=%s default=%s' % (self.map_dir, self.map_name)))

    def get_node_state(self, request, response):
        response.success = True
        return response

    def save_srv_callback(self, request, response):
        os.makedirs(self.map_dir, exist_ok=True)
        # RViz 输入框：空则用默认 map_01；有内容则只用 basename
        req_name = ''
        if request is not None and getattr(request, 'name', None) is not None:
            req_name = str(request.name.data).strip()
        map_name = os.path.basename(req_name) if req_name else self.map_name
        if not map_name:
            map_name = self.map_name
        # 去掉误带的扩展名
        if map_name.endswith('.yaml') or map_name.endswith('.pgm'):
            map_name = os.path.splitext(map_name)[0]

        out_prefix = os.path.join(self.map_dir, map_name)
        self.get_logger().info('\033[1;32m%s\033[0m' % ('save map: %s' % out_prefix))
        cmd = (
            'ros2 run nav2_map_server map_saver_cli -f "%s" '
            '--ros-args -r map:=/map -p map_subscribe_transient_local:=true' % out_prefix
        )
        ret = os.system(cmd)
        if ret == 0:
            response.result = SaveMap.Response.RESULT_SUCCESS
        else:
            response.result = SaveMap.Response.RESULT_UNDEFINED_FAILURE
            self.get_logger().error('map_saver_cli failed, code=%s' % ret)
        return response


def main():
    node = MapSaveNode('map_save_node')
    rclpy.spin(node)
    rclpy.shutdown()
    node.destroy_node()


if __name__ == '__main__':
    main()
