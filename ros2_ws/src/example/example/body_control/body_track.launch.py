from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    model_name = LaunchConfiguration('model_name', default='yolo26n')
    model_name_arg = DeclareLaunchArgument('model_name', default_value=model_name)
    model_size_arg = DeclareLaunchArgument('model_size', default_value='0')
    conf_arg = DeclareLaunchArgument('conf', default_value='0.5')
    yolo_display_arg = DeclareLaunchArgument('yolo_display', default_value='false')
    display_arg = DeclareLaunchArgument('display', default_value='true')
    target_class = LaunchConfiguration('target_class', default='person')
    target_class_arg = DeclareLaunchArgument('target_class', default_value=target_class)

    model_size = ParameterValue(LaunchConfiguration('model_size', default='0'), value_type=int)
    conf = ParameterValue(LaunchConfiguration('conf', default='0.5'), value_type=float)
    yolo_display = ParameterValue(LaunchConfiguration('yolo_display', default='false'), value_type=bool)
    display = ParameterValue(LaunchConfiguration('display', default='true'), value_type=bool)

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
        name='yolo',
        output='screen',
        parameters=[{
            'start': False,
            'model': model_name,
            'model_size': model_size,
            'conf': conf,
            'task': 'detect',
            'display': yolo_display,
        }]
    )

    body_track_node = Node(
        package='example',
        executable='body_track',
        output='screen',
        parameters=[{
            'display': display,
            'target_class': target_class,
        }]
    )

    return [
        model_name_arg,
        model_size_arg,
        conf_arg,
        yolo_display_arg,
        display_arg,
        target_class_arg,
        controller_launch,
        compressed_to_raw_launch,
        yolo_node,
        body_track_node,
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
