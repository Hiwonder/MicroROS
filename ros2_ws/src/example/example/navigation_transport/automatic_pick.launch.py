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
    os.environ.setdefault('need_compile', 'False')
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        controller_package_path = get_package_share_directory('controller')
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'

    enable_display = LaunchConfiguration('enable_display', default='false')
    target_color = LaunchConfiguration('target_color', default='red')
    start_controller = LaunchConfiguration('start_controller', default='true')
    debug = LaunchConfiguration('debug', default='false')
    config_path = LaunchConfiguration(
        'config_path',
        default='/home/ubuntu/ros2_ws/src/example/example/navigation_transport/config/pick_config.yaml')

    enable_display_arg = DeclareLaunchArgument('enable_display', default_value=enable_display)
    target_color_arg = DeclareLaunchArgument('target_color', default_value=target_color)
    start_controller_arg = DeclareLaunchArgument('start_controller', default_value=start_controller)
    debug_arg = DeclareLaunchArgument(
        'debug', default_value=debug,
        description='If true, set_target_color first calibrates pick pose then picks.')
    config_path_arg = DeclareLaunchArgument('config_path', default_value=config_path)

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(controller_package_path, 'launch/controller.launch.py')),
        condition=IfCondition(start_controller),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    automatic_pick_node = Node(
        package='example',
        executable='automatic_pick',
        output='screen',
        parameters=[{
            'display': enable_display,
            'debug': debug,
            'config_path': config_path,
        }],
    )

    return [
        enable_display_arg,
        target_color_arg,
        start_controller_arg,
        debug_arg,
        config_path_arg,
        controller_launch,
        compressed_to_raw_launch,
        automatic_pick_node,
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
