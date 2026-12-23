from sdk.namespace import namespace_actions, robot_namespace, robot_master
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction

def launch_setup(context):
    compiled = os.environ['need_compile']
    if compiled == 'True':
        example_package_path = get_package_share_directory('example')
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        example_package_path = '/home/ubuntu/ros2_ws/src/example'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    debug = LaunchConfiguration('debug', default='false')
    broadcast = LaunchConfiguration('broadcast', default='false')
    enable_display = LaunchConfiguration('enable_display', default='true')
    place_without_color = LaunchConfiguration('place_without_color', default='true')
    place_position = LaunchConfiguration('place_position', default="[1.0, 1.0, 0.0, 0.0, 0.0]")
    robot_name = robot_namespace(context)
    master_name = robot_master(context)

    conf = LaunchConfiguration('conf', default=0.75)
    conf_arg = DeclareLaunchArgument('conf', default_value=conf)
    model_name = LaunchConfiguration('model_name', default='best_FourLineFollowing')
    model_name_arg = DeclareLaunchArgument('model_name', default_value=model_name)
    model_size = LaunchConfiguration('model_size', default='640')
    model_size_arg = DeclareLaunchArgument('model_size', default_value=model_size)
    yolo_display = LaunchConfiguration('yolo_display', default='false')
    yolo_display_arg = DeclareLaunchArgument('yolo_display', default_value=yolo_display)

    debug_arg = DeclareLaunchArgument('debug', default_value=debug)
    broadcast_arg = DeclareLaunchArgument('broadcast', default_value=broadcast)
    enable_display_arg = DeclareLaunchArgument('enable_display', default_value=enable_display)
    place_without_color_arg = DeclareLaunchArgument('place_without_color', default_value=place_without_color)
    place_position_arg = DeclareLaunchArgument('place_position', default_value=place_position)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)

    self_driving_automatic_pick = Node(
        package='example',
        executable='self_driving_automatic_pick',
        output='screen',
        parameters=[os.path.join(example_package_path, 'config/self_driving_automatic_pick_roi.yaml'), {'debug': debug, 'broadcast': broadcast, 'enable_display': enable_display, 'place_without_color': place_without_color, 'place_position': place_position}]
    )

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    yolo_node = Node(
            package='example',
            executable='yolo_node',
            output='screen',
            parameters=[{
                'classes': ['go', 'right', 'park', 'red', 'green', 'crosswalk', 'one', 'two'],
                'model': model_name,
                'model_size': model_size,
                'conf': conf,
                'task': 'detect',
                'display': yolo_display
                }]
    )

    return [debug_arg,
            broadcast_arg,
            enable_display_arg,
            place_without_color_arg,
            place_position_arg,
            master_name_arg,
            robot_name_arg,
            conf_arg,
            model_name_arg,
            model_size_arg,
            yolo_display_arg,
            self_driving_automatic_pick,
            controller_launch,
            compressed_to_raw_launch,
            yolo_node,
            ]

def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])

if __name__ == '__main__':

    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
