from sdk.namespace import namespace_actions, robot_namespace
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        controller_pkg = get_package_share_directory('controller')
        peripherals_package_path = get_package_share_directory('peripherals')
        config_path = os.path.join(
            get_package_share_directory('smart_logistics'),
            'config', 'pick_config.yaml')
    else:
        controller_pkg = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        config_path = '/home/ubuntu/ros2_ws/src/smart_logistics/config/pick_config.yaml'

    debug = LaunchConfiguration('debug', default='false')
    display = LaunchConfiguration('display', default='true')
    debug_arg = DeclareLaunchArgument(
        'debug',
        default_value=debug,
        description='If true, /smart_logistics/pick first calibrates '
                    'pick pose (place pose + block in gripper) then picks.',
    )
    display_arg = DeclareLaunchArgument(
        'display',
        default_value=display,
        description='If true, show local OpenCV window for color pick.',
    )
    debug_on = debug.perform(context).strip().lower() in ('true', '1', 'yes', 'on')
    display_on = display.perform(context).strip().lower() in ('true', '1', 'yes', 'on')

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_pkg, 'launch/controller.launch.py')),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    web_video_server = ExecuteProcess(
        cmd=['ros2', 'run', 'web_video_server', 'web_video_server',
             '--ros-args', '-r', '__ns:=/' + robot_namespace(context), '--log-level', 'warn'],
        output='screen',
    )

    line_follow_node = Node(
        package='example',
        executable='line_follow',
        output='screen',
    )

    color_pick_node = Node(
        package='smart_logistics',
        executable='logistics_color_pick',
        name='color_track_pick',
        output='screen',
        parameters=[{
            'debug': debug_on,
            'display': display_on,
            'config_path': config_path,
        }],
    )

    smart_logistics_node = Node(
        package='smart_logistics',
        executable='smart_logistics',
        output='screen',
    )

    return [
        debug_arg,
        display_arg,
        controller_launch,
        compressed_to_raw_launch,
        # web_video_server,
        line_follow_node,
        color_pick_node,
        smart_logistics_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup),
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
