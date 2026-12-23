import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, Twist
from nav_msgs.msg import Path 
from std_srvs.srv import Trigger
from interfaces.msg import ObjectsInfo
from std_msgs.msg import Bool, Int32
from visualization_msgs.msg import Marker, MarkerArray
import time
import math
import yaml
import os
import collections
import numpy as np

from tf2_ros import Buffer, TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

class RoadNetworkNavigator(Node):
    def __init__(self):
        super().__init__('road_network_navigator', namespace=os.environ.get('ROS_NAMESPACE', ''))

        self.declare_parameter('file_name', 'road_network')
        
        self.frame_id = 'map'
        self.base_frame_id = self.get_namespace().strip('/') + '/base_link' if self.get_namespace().strip('/') else 'base_link'
        self.cmd_vel_topic = 'controller/cmd_vel'
        
        self.waypoints = {}        
        self.adjacency_list = {}   
        self.current_index = 0     
        self.target_index = None   
        self.active_goal_index = None 
        self.is_moving = False
        
        self.current_execution_path = [] 
        self.paused_path = []
        self.paused_goal_index = None
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.debug_last_reach_time = 0.0
        self.min_reach_interval = 0.5 
        
        self.traffic_signs_status = None 
        self.last_sign_time = 0.0
        self.sign_validity_period = 3.0
        self.waiting_for_light = False     
        self.traffic_light_waypoint_id = 16
        self.stop_signal_triggered = False

        self.path_cmd_pub = self.create_publisher(Path, 'final_path_commands', 1)
        self.nav_pub = self.create_publisher(PoseStamped, 'nav_goal', 1)
        self.marker_pub = self.create_publisher(MarkerArray, 'waypoint_markers', 1)
        self.mecanum_pub = self.create_publisher(Twist, '%s' % self.cmd_vel_topic, 1)
        self.final_reach_pub = self.create_publisher(Bool, 'road_network_navigator/reach_final', 1)
        
        self.create_subscription(Bool, 'navigation_controller/reach_goal', self.reach_callback, 1)
        self.create_subscription(Int32, 'request_waypoint', self.command_callback, 1)
        self.create_service(Trigger, '~/stop', self.stop_callback)
        self.create_service(Trigger, '~/resume', self.resume_callback)

        self.declare_parameter('use_yolo_detect', True)
        self.use_yolo_detect = self.get_parameter('use_yolo_detect').get_parameter_value().bool_value
        self.get_logger().info(f'use_yolo_detect: {self.use_yolo_detect}')
        if self.use_yolo_detect:
            self.create_subscription(ObjectsInfo, 'yolo/object_detect', self.get_object_callback, 1)

            self.yolo_client = self.create_client(Trigger, 'yolo/start')
            if self.yolo_client.wait_for_service(timeout_sec=10.0):
                self.yolo_client.call_async(Trigger.Request())
                self.get_logger().info("\033[1;32m yolo start\033[0m")
            else:
                self.get_logger().warn("\033[1;32m yolo no start\033[0m")

        self.load_waypoints_from_file()
        self.create_timer(1.0, self.publish_visualization)
        self.create_timer(0.2, self.check_traffic_light_loop)
        self.create_timer(0.1, self.timer_dynamic_viz_callback)

    def get_robot_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform(self.frame_id, self.base_frame_id,rclpy.time.Time())
            return [trans.transform.translation.x, trans.transform.translation.y]
        except (LookupException, ConnectivityException, ExtrapolationException):
            return None

    def get_object_callback(self, msg):

        self.objects_info = msg.objects
        if self.objects_info:
            for i in self.objects_info:
                class_name = i.class_name
                if class_name == 'red' or class_name == 'green':
                    self.traffic_signs_status = i
                    self.last_sign_time = self.get_clock().now().nanoseconds / 1e9

                    width = abs(i.box[2] - i.box[0])
                    height = abs(i.box[3] - i.box[1])
                    area = width * height

                    if class_name == 'red' and area > 2300:
                        self.stop_signal_triggered = True 
                    break

    def check_traffic_light_loop(self):

        current_time = self.get_clock().now().nanoseconds / 1e9

        time_since_sign = current_time - self.last_sign_time
        
        memory_status = None
        current_area = 0  

        if self.traffic_signs_status and time_since_sign < 3.0:
            memory_status = self.traffic_signs_status.class_name           

            box = self.traffic_signs_status.box
            width = abs(box[2] - box[0])
            height = abs(box[3] - box[1])
            current_area = width * height
        else:
            memory_status = None 

        if self.waiting_for_light:
            self.mecanum_pub.publish(Twist())
            
            self.get_logger().info(f"Waiting for green light... Status: {memory_status}, Area: {int(current_area)}", throttle_duration_sec=1.0)
            if memory_status == 'green':
                self.get_logger().info(">>> Green light detected! Resuming movement.")
                self.waiting_for_light = False
                self.stop_signal_triggered = False
                self.resume_path_from_current_pose()
            return

        if self.is_moving:
            robot_pos = self.get_robot_pose()
            if robot_pos is None: return

            if self.traffic_light_waypoint_id not in self.waypoints: return
            
            light_pose = self.waypoints[self.traffic_light_waypoint_id]
            dx = robot_pos[0] - float(light_pose[0])
            dy = robot_pos[1] - float(light_pose[1])
            dist = math.sqrt(dx**2 + dy**2)

            check_dist_range = 1.5 
            
            if dist < check_dist_range and memory_status == 'red' and self.stop_signal_triggered:
                    self.get_logger().warn(f"!!! RED LIGHT STOP: Area {int(current_area)} (Dist: {dist:.2f}m) !!!")
                    
                    self.waiting_for_light = True
                    self.is_moving = False
                    self.stop_signal_triggered = False
                    
                    self.mecanum_pub.publish(Twist())
                    
                    empty_path = Path()
                    empty_path.header.frame_id = self.frame_id
                    self.path_cmd_pub.publish(empty_path)
                
    def load_waypoints_from_file(self):
        file_name = self.get_parameter('file_name').get_parameter_value().string_value
        file_path = '/home/ubuntu/ros2_ws/src/road_network/config/' + file_name + '.yaml'
        self.get_logger().info(f"Loading waypoint file: {file_path}")
        if not os.path.exists(file_path):
            self.get_logger().error(f"File not found: {file_path}")
            return
        try:
            with open(file_path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)
                if 'waypoints' in data:
                    raw_list = data['waypoints']
                    self.waypoints = {} 
                    self.adjacency_list = {}
                    for item in raw_list:
                        nid = item['id']
                        self.waypoints[nid] = item['pose'] 
                        neighbors = item.get('to', [])
                        self.adjacency_list[nid] = neighbors
                    self.get_logger().info(f"Network loaded successfully with {len(self.waypoints)} nodes")
        except Exception as e:
            self.get_logger().error(f"Failed to load waypoints: {e}")

    def build_graph_log(self):
        pass

    def find_shortest_path(self, start_idx, goal_idx):

        if start_idx == goal_idx: return [start_idx]
        if start_idx not in self.adjacency_list or goal_idx not in self.adjacency_list:
            self.get_logger().error(f"Start {start_idx} or Goal {goal_idx} not in network")
            return None
        queue = collections.deque([(start_idx, [start_idx])])
        visited = set([start_idx])
        while queue:
            current, path = queue.popleft()
            if current not in self.adjacency_list: continue
            for neighbor in self.adjacency_list[current]:
                if neighbor == goal_idx: return path + [neighbor]
                if neighbor not in visited:
                    visited.add(neighbor)
                    queue.append((neighbor, path + [neighbor]))
        return None 

    def command_callback(self, msg):
        target = msg.data
        if target not in self.waypoints:
            self.get_logger().warn(f"Target node ID {target} does not exist!")
            return

        preempting = self.is_moving or self.waiting_for_light or self.target_index is not None
        if preempting:
            self.get_logger().info(f"Preempt current path, new target: Node {target}")
            self.cancel_active_path()

        self.target_index = target
        self.get_logger().info(f"Received command: target Node {target}")

        if preempting:
            if not self.generate_path_from_current_pose():
                self.generate_new_path_sequence()
            return

        if target == self.current_index:
            self.get_logger().info("Already at the target node.")
            msg_finish = Bool(); msg_finish.data = True
            self.final_reach_pub.publish(msg_finish)
            return

        self.generate_new_path_sequence()

    def cancel_active_path(self):
        empty_path = Path()
        empty_path.header.frame_id = self.frame_id
        self.path_cmd_pub.publish(empty_path)
        self.mecanum_pub.publish(Twist())
        self.is_moving = False
        self.waiting_for_light = False
        self.active_goal_index = None
        self.current_execution_path = []
        self.publish_dense_path_marker([])

    def stop_callback(self, request, response):
        del request
        self.paused_path = list(self.current_execution_path)
        self.paused_goal_index = self.active_goal_index
        self.cancel_active_path()
        response.success = True
        response.message = 'navigation stopped; path saved for resume'
        return response

    def resume_callback(self, request, response):
        del request
        if not self.paused_path:
            response.success = False
            response.message = 'no paused navigation path'
            return response
        self.current_execution_path = list(self.paused_path)
        self.active_goal_index = self.paused_goal_index
        self.is_moving = True
        self.send_path_to_controller(Path(header=self._path_header(), poses=self.current_execution_path), self.active_goal_index)
        response.success = True
        response.message = 'navigation resumed'
        return response

    def _path_header(self):
        from std_msgs.msg import Header
        header = Header()
        header.frame_id = self.frame_id
        header.stamp = self.get_clock().now().to_msg()
        return header

    def generate_path_from_current_pose(self):
        if self.target_index is None:
            return False

        robot_pos = self.get_robot_pose()
        if robot_pos is None:
            self.get_logger().warn("No robot pose, use last waypoint")
            return False

        result = self.get_replan_entry(robot_pos, self.target_index)
        if result is None:
            self.get_logger().warn("No road entry, use last waypoint")
            return False

        projection, node_path_list = result
        if not node_path_list:
            self.get_logger().error("No valid path found.")
            self.is_moving = False
            return True

        self.publish_planned_path(node_path_list)

        path_msg = Path()
        path_msg.header.frame_id = self.frame_id
        first_pose = self.waypoints[node_path_list[0]]

        if self.get_point_distance(projection, first_pose) > 0.03:
            path_msg.poses.extend(self.create_dense_points(projection, first_pose))

        for i in range(len(node_path_list) - 1):
            start_id = node_path_list[i]
            end_id = node_path_list[i + 1]
            path_msg.poses.extend(self.create_dense_points(self.waypoints[start_id], self.waypoints[end_id]))

        if len(path_msg.poses) == 0:
            self.get_logger().info("Already near the target node.")
            self.current_index = self.target_index
            self.target_index = None
            self.active_goal_index = None
            self.is_moving = False
            self.current_execution_path = []
            self.publish_planned_path([])
            finish_msg = Bool()
            finish_msg.data = True
            self.final_reach_pub.publish(finish_msg)
            return True

        self.send_path_to_controller(path_msg, self.target_index)
        return True

    def get_replan_entry(self, robot_pos, target_idx):
        nearest_id = self.get_nearest_waypoint(robot_pos)
        if nearest_id is not None and self.get_point_distance(robot_pos, self.waypoints[nearest_id]) < 0.10:
            node_path = self.find_shortest_path(nearest_id, target_idx)
            if node_path:
                return self.waypoints[nearest_id], node_path

        best = None
        for start_id, neighbors in self.adjacency_list.items():
            if start_id not in self.waypoints:
                continue
            for end_id in neighbors:
                if end_id not in self.waypoints:
                    continue
                dist, projection = self.get_segment_projection(robot_pos, self.waypoints[start_id], self.waypoints[end_id])
                node_path = self.find_shortest_path(end_id, target_idx)
                if not node_path:
                    continue
                score = dist + self.get_point_distance(projection, self.waypoints[end_id]) + self.get_node_path_distance(node_path)
                if best is None or score < best[0]:
                    best = (score, projection, node_path)

        if best is not None:
            return best[1], best[2]

        if nearest_id is None:
            return None
        node_path = self.find_shortest_path(nearest_id, target_idx)
        if not node_path:
            return None
        return self.waypoints[nearest_id], node_path

    def get_nearest_waypoint(self, point):
        nearest_id = None
        min_dist = float('inf')
        for node_id, pose in self.waypoints.items():
            dist = self.get_point_distance(point, pose)
            if dist < min_dist:
                min_dist = dist
                nearest_id = node_id
        return nearest_id

    def get_segment_projection(self, point, p1, p2):
        px, py = float(point[0]), float(point[1])
        ax, ay = float(p1[0]), float(p1[1])
        bx, by = float(p2[0]), float(p2[1])
        dx = bx - ax
        dy = by - ay
        length_sq = dx * dx + dy * dy
        if length_sq < 0.0001:
            return self.get_point_distance(point, p1), [ax, ay]
        t = ((px - ax) * dx + (py - ay) * dy) / length_sq
        t = max(0.0, min(1.0, t))
        projection = [ax + dx * t, ay + dy * t]
        return self.get_point_distance(point, projection), projection

    def get_node_path_distance(self, node_path):
        distance = 0.0
        for i in range(len(node_path) - 1):
            distance += self.get_point_distance(self.waypoints[node_path[i]], self.waypoints[node_path[i + 1]])
        return distance

    def get_point_distance(self, p1, p2):
        return math.sqrt((float(p1[0]) - float(p2[0])) ** 2 + (float(p1[1]) - float(p2[1])) ** 2)

    def generate_new_path_sequence(self):

        if self.target_index is None: return

        node_path_list = self.find_shortest_path(self.current_index, self.target_index)
        if not node_path_list or len(node_path_list) < 2:
            self.get_logger().error("No valid path found.")
            self.is_moving = False
            return
        
        segment_end_index = self.target_index 

        self.publish_planned_path(node_path_list)

        full_path_msg = Path()
        full_path_msg.header.frame_id = self.frame_id
        
        for i in range(len(node_path_list) - 1):
            start_id = node_path_list[i]
            end_id = node_path_list[i+1]
            
            start_pt = self.waypoints[start_id]
            end_pt = self.waypoints[end_id]     
            
            segment_points = self.create_dense_points(start_pt, end_pt)
            full_path_msg.poses.extend(segment_points)

        self.send_path_to_controller(full_path_msg, segment_end_index)

    def send_path_to_controller(self, path_msg, segment_end_index):

        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        total_points = len(path_msg.poses)
        if total_points > 0:

            self.current_execution_path = path_msg.poses 
            self.path_cmd_pub.publish(path_msg) 
            self.get_logger().info(f"Path command sent with {total_points} points") 
            self.is_moving = True
            self.active_goal_index = segment_end_index

    def timer_dynamic_viz_callback(self):

        if not self.is_moving or not self.current_execution_path:  
            self.publish_dense_path_marker([]) 
            return

        robot_pos = self.get_robot_pose()
        if robot_pos is None: return

        rx, ry = robot_pos[0], robot_pos[1]
        min_dist = float('inf')
        closest_idx = 0
        
        for i, pose_stamped in enumerate(self.current_execution_path):
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y
            dist = (px - rx)**2 + (py - ry)**2
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        start_viz_idx = max(0, closest_idx - 1)
        remaining_poses = self.current_execution_path[start_viz_idx:]

        self.publish_dense_path_marker(remaining_poses)

    def publish_dense_path_marker(self, pose_list):

        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.ns = "active_path"
        marker.id = 8888
        marker.type = Marker.LINE_STRIP
        
        if len(pose_list) < 2:
            marker.action = Marker.DELETE
        else:
            marker.action = Marker.ADD

        marker.scale.x = 0.08
        marker.color.r = 1.0; marker.color.g = 0.0; marker.color.b = 0.0; marker.color.a = 1.0 

        for pose_stamped in pose_list:
            p = Point()
            p.x = pose_stamped.pose.position.x
            p.y = pose_stamped.pose.position.y
            p.z = 0.05 
            marker.points.append(p)
        
        ma = MarkerArray()
        ma.markers.append(marker)
        self.marker_pub.publish(ma)
        
    def resume_path_from_current_pose(self):

        robot_pos = self.get_robot_pose()
        if robot_pos is None:
            self.get_logger().error("Cannot get robot pose, breakpoint recovery failed")
            return

        if not self.current_execution_path:
            self.get_logger().warn("No historical path in memory, attempting to replan...")
            self.generate_new_path_sequence()
            return

        min_dist = float('inf')
        closest_idx = 0
        
        rx, ry = robot_pos[0], robot_pos[1]
        
        for i, pose_stamped in enumerate(self.current_execution_path):
            px = pose_stamped.pose.position.x
            py = pose_stamped.pose.position.y
            dist = (px - rx)**2 + (py - ry)**2
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
        
        if closest_idx >= len(self.current_execution_path) - 1:
            self.get_logger().warn("Robot is already near the path end; forcing arrival.")
            self.is_moving = False
            return

        start_slice_idx = min(closest_idx + 2, len(self.current_execution_path) - 1)
        
        remaining_poses = self.current_execution_path[start_slice_idx:]
        
        self.get_logger().info(f"Breakpoint recovery: resuming from point {closest_idx}/{len(self.current_execution_path)}")

        recovered_path = Path()
        recovered_path.header.frame_id = self.frame_id
        recovered_path.poses = remaining_poses
        self.send_path_to_controller(recovered_path, self.active_goal_index)

    def create_dense_points(self, p1, p2):

        points = []
        step = 0.05 
        dx = float(p2[0]) - float(p1[0])
        dy = float(p2[1]) - float(p1[1])
        dist = math.sqrt(dx**2 + dy**2)
        
        if dist < 0.01: return [] 

        num = int(dist / step)
        if num < 1: num = 1
        
        travel_yaw = math.atan2(dy, dx)
        travel_q = self.euler_to_quaternion(travel_yaw)

        final_q = travel_q
        if len(p2) >= 3:
            custom_yaw = float(p2[2])
            final_q = self.euler_to_quaternion(custom_yaw)

        for j in range(num):
            t = j / float(num)
            pose = PoseStamped()
            pose.header.frame_id = self.frame_id
            pose.pose.position.x = float(p1[0]) + dx * t
            pose.pose.position.y = float(p1[1]) + dy * t
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = travel_q[0]
            pose.pose.orientation.y = travel_q[1]
            pose.pose.orientation.z = travel_q[2]
            pose.pose.orientation.w = travel_q[3]
            points.append(pose)
            
        end_pose = PoseStamped()
        end_pose.header.frame_id = self.frame_id
        end_pose.pose.position.x = float(p2[0])
        end_pose.pose.position.y = float(p2[1])
        end_pose.pose.position.z = 0.0

        end_pose.pose.orientation.x = final_q[0]
        end_pose.pose.orientation.y = final_q[1]
        end_pose.pose.orientation.z = final_q[2]
        end_pose.pose.orientation.w = final_q[3]
        points.append(end_pose)
        return points

    def reach_callback(self, msg):

        if not msg.data:

            if self.waiting_for_light:
                self.get_logger().info(">> Goal cancelled during red light wait; pausing recovery.")
                self.is_moving = False
                return

            self.get_logger().warn(">>> Goal failed/aborted; attempting [Breakpoint Recovery] ...")
            self.is_moving = False 
            self.resume_path_from_current_pose()
            return

        current_time = self.get_clock().now().nanoseconds / 1e9
        time_diff = current_time - self.debug_last_reach_time
        
        if time_diff < self.min_reach_interval:
            return
        
        self.debug_last_reach_time = current_time
        
        if self.is_moving and self.active_goal_index is not None:
            self.current_index = self.active_goal_index
            self.get_logger().info(f">>> Reached segment end: Node {self.current_index}")
            
            if self.current_index == self.target_index:
                self.get_logger().info("\033[1;32m=== Task Completed: Reached final target ===\033[0m")
                self.is_moving = False
                self.target_index = None
                self.active_goal_index = None
                self.publish_planned_path([]) 
                finish_msg = Bool()
                finish_msg.data = True
                self.final_reach_pub.publish(finish_msg)
            else:
                self.get_logger().info("Segment finished, planning remaining path...")

                self.generate_new_path_sequence()

    def publish_planned_path(self, path_indices):

        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.ns = "active_path"
        marker.id = 8888
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD if len(path_indices) > 1 else Marker.DELETE
        marker.scale.x = 0.08 
        marker.color.r = 1.0; marker.color.g = 0.0; marker.color.b = 0.0; marker.color.a = 1.0 

        for idx in path_indices:
            if idx in self.waypoints:
                pt_data = self.waypoints[idx]
                p = Point(x=float(pt_data[0]), y=float(pt_data[1]), z=0.05) 
                marker.points.append(p)
        
        ma = MarkerArray()
        ma.markers.append(marker)
        self.marker_pub.publish(ma)

    def publish_visualization(self):

        if not self.waypoints: return
        marker_array = MarkerArray()

        edge_marker = Marker()
        edge_marker.header.frame_id = self.frame_id
        edge_marker.ns = "graph_edges"
        edge_marker.id = 9999
        edge_marker.type = Marker.LINE_LIST
        edge_marker.action = Marker.ADD
        edge_marker.scale.x = 0.05
        edge_marker.color.r = 0.0 
        edge_marker.color.g = 1.0 
        edge_marker.color.b = 0.0 
        edge_marker.color.a = 0.6
        
        for start_id, neighbors in self.adjacency_list.items():
            start_pose = self.waypoints[start_id]
            for end_id in neighbors:
                if end_id in self.waypoints:
                    end_pose = self.waypoints[end_id]
                    p1 = Point(x=float(start_pose[0]), y=float(start_pose[1]), z=0.0)
                    p2 = Point(x=float(end_pose[0]), y=float(end_pose[1]), z=0.0)
                    edge_marker.points.append(p1)
                    edge_marker.points.append(p2)
        marker_array.markers.append(edge_marker)

        for nid, pose_data in self.waypoints.items():

            disk_marker = Marker()
            disk_marker.header.frame_id = self.frame_id
            disk_marker.ns = "node_disks"
            disk_marker.id = nid           
            disk_marker.type = Marker.CYLINDER
            disk_marker.action = Marker.ADD
            
            disk_marker.pose.position.x = float(pose_data[0])
            disk_marker.pose.position.y = float(pose_data[1])
            disk_marker.pose.position.z = 0.01
            
            disk_marker.pose.orientation.w = 1.0
            
            disk_marker.scale.x = 0.10
            disk_marker.scale.y = 0.10
            disk_marker.scale.z = 0.01  
            
            disk_marker.color.r = 1.0
            disk_marker.color.g = 0.0
            disk_marker.color.b = 0.0
            disk_marker.color.a = 1.0

            marker_array.markers.append(disk_marker)
           
            text_marker = Marker()
            text_marker.header.frame_id = self.frame_id
            text_marker.ns = "node_ids"
            text_marker.id = nid
            text_marker.type = Marker.TEXT_VIEW_FACING
            text_marker.action = Marker.ADD
            text_marker.text = str(nid)
            text_marker.scale.z = 0.10 
            text_marker.color.r = 1.0 
            text_marker.color.g = 0.0 
            text_marker.color.b = 0.0
            text_marker.color.a = 1.0
            text_marker.pose.position.x = float(pose_data[0])
            text_marker.pose.position.y = float(pose_data[1])+0.1
            text_marker.pose.position.z = 0.05
            marker_array.markers.append(text_marker)

        self.marker_pub.publish(marker_array)

    def euler_to_quaternion(self, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        return [0.0, 0.0, sy, cy]

def main(args=None):
    rclpy.init(args=args)
    node = RoadNetworkNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
