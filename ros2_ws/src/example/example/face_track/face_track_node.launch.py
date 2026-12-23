from sdk.namespace import namespace_actions
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
    enable_display = LaunchConfiguration('enable_display')
    debug = LaunchConfiguration('debug')
    enable_display_arg = DeclareLaunchArgument(
        'enable_display', default_value='true')
    debug_arg = DeclareLaunchArgument('debug', default_value='true')

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
        condition=IfCondition(debug),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    face_track_node = Node(
        package='example',
        executable='face_track',
        output='screen',
        parameters=[{
            'enable_display': enable_display,
            'debug': debug,
        }],
    )

    return [
        enable_display_arg,
        debug_arg,
        controller_launch,
        compressed_to_raw_launch,
        face_track_node,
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
