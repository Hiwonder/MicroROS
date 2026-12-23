from sdk.namespace import namespace_actions, robot_namespace
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    start_agent = LaunchConfiguration('start_agent', default='false')
    enable_lidar_filter = LaunchConfiguration('enable_lidar_filter', default='true')
    enable_joystick = LaunchConfiguration('enable_joystick', default='true')

    if compiled == 'True':
        controller_path = get_package_share_directory('controller')
        peripherals_path = get_package_share_directory('peripherals')
        app_path = get_package_share_directory('app')
        bringup_path = get_package_share_directory('bringup')
        agent_launch = os.path.join(get_package_share_directory('micro_ros_agent'), 'launch', 'micro_ros_agent_launch.py')
        peripherals_launch = os.path.join(peripherals_path, 'launch/compressed_to_raw.launch.py')
    else:
        controller_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_path = '/home/ubuntu/ros2_ws/src/peripherals'
        app_path = '/home/ubuntu/ros2_ws/src/app'
        bringup_path = '/home/ubuntu/ros2_ws/src/bringup'
        agent_launch = '/home/ubuntu/ros2_ws/src/micro_ros/micro_ros_agent/launch/micro_ros_agent_launch.py'
        peripherals_launch = '/home/ubuntu/ros2_ws/src/peripherals/launch/compressed_to_raw.launch.py'
    micro_ros_agent_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(agent_launch),
        condition=IfCondition(start_agent),
    )

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_path, 'launch/controller.launch.py')),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(peripherals_launch),
    )

    lidar_filter_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_path, 'launch/lidar_filter.launch.py')),
        condition=IfCondition(enable_lidar_filter),
    )

    joystick_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_path, 'launch/joystick_control.launch.py')),
        condition=IfCondition(enable_joystick),
    )

    app_start_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_path, 'launch/start_app.launch.py')),
    )

    web_video_server_node = Node(
        package='web_video_server',
        executable='web_video_server',
        output='screen',
        arguments=['--ros-args', '--log-level', 'warn'],
    )

    rosbridge_pythonpath = '/home/ubuntu/ros2_ws/src/python_overlay'
    existing_pythonpath = os.environ.get('PYTHONPATH', '')
    if existing_pythonpath:
        rosbridge_pythonpath = rosbridge_pythonpath + os.pathsep + existing_pythonpath
    # Guard patches Tornado get() before 101; values come from .typerc only.
    rosbridge_websocket_node = ExecuteProcess(
        cmd=[
            'python3',
            os.path.join(bringup_path, 'scripts', 'rosbridge_handshake_guard.py'),
            '--ros-args',
            '-r', '__ns:=/' + robot_namespace(context),
            '-p', 'port:=9090',
            '--log-level', 'error',
        ],
        additional_env={'PYTHONPATH': rosbridge_pythonpath},
        output='screen',
    )

    actions = [
        micro_ros_agent_launch,
        controller_launch,
        compressed_to_raw_launch,
        lidar_filter_launch,
        joystick_control_launch,
        app_start_launch,
        web_video_server_node,
        rosbridge_websocket_node,
    ]

    return actions

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
