from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def launch_setup(context):
    compiled = os.environ['need_compile']
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
        example_package_path = get_package_share_directory('example')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        example_package_path = '/home/ubuntu/ros2_ws/src/example'

    debug = LaunchConfiguration('debug', default='true')
    enable_display = LaunchConfiguration('enable_display', default='true')
    debug_arg = DeclareLaunchArgument('debug', default_value=debug)
    enable_display_arg = DeclareLaunchArgument(
        'enable_display', default_value=enable_display)

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
        condition=IfCondition(debug),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    body_control_node = Node(
        package='example',
        executable='body_control',
        output='screen',
        parameters=[{
            'debug': debug,
            'enable_display': enable_display,
        }],
    )

    return [debug_arg,
            enable_display_arg,
            controller_launch,
            compressed_to_raw_launch,
            body_control_node,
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
