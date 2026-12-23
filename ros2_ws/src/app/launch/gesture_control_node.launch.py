from sdk.namespace import namespace_actions
import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription, LaunchService
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, OpaqueFunction, GroupAction, DeclareLaunchArgument

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    debug = LaunchConfiguration('debug', default='false')
    debug_arg = DeclareLaunchArgument('debug', default_value=debug)
    # display 只控制本地 imshow，不影响 image_result 发布
    display_arg = DeclareLaunchArgument('display', default_value=debug)
    turn_speed_arg = DeclareLaunchArgument('turn_speed', default_value='1.0')
    turn_duration_arg = DeclareLaunchArgument('turn_duration', default_value='0.0')
    # gesture 3 (left / +az) and 4 (right / -az) tuned separately
    turn_duration_comp_left_arg = DeclareLaunchArgument(
        'turn_duration_comp_left', default_value='-1.5')
    turn_duration_comp_right_arg = DeclareLaunchArgument(
        'turn_duration_comp_right', default_value='-1.20')
    linear_speed_arg = DeclareLaunchArgument('linear_speed', default_value='0.2')
    linear_duration_arg = DeclareLaunchArgument('linear_duration', default_value='1.0')
    linear_duration_comp_arg = DeclareLaunchArgument('linear_duration_comp', default_value='0.0')
    debug_param = ParameterValue(LaunchConfiguration('debug'), value_type=bool)
    display = ParameterValue(LaunchConfiguration('display'), value_type=bool)

    if compiled == 'True':
        controller_package_path = get_package_share_directory('controller')
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'

    gesture_control_node = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(peripherals_package_path, 'launch/lidar_filter.launch.py')),
            condition=IfCondition(debug),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(controller_package_path, 'launch/controller.launch.py')),
            condition=IfCondition(debug),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
            condition=IfCondition(debug),
        ),
        Node(
            package='app',
            executable='gesture_control_node',
            output='screen',
            parameters=[{
                'debug': debug_param,
                'display': display,
                'turn_speed': ParameterValue(
                    LaunchConfiguration('turn_speed'), value_type=float),
                'turn_duration': ParameterValue(
                    LaunchConfiguration('turn_duration'), value_type=float),
                'turn_duration_comp_left': ParameterValue(
                    LaunchConfiguration('turn_duration_comp_left'), value_type=float),
                'turn_duration_comp_right': ParameterValue(
                    LaunchConfiguration('turn_duration_comp_right'), value_type=float),
                'linear_speed': ParameterValue(
                    LaunchConfiguration('linear_speed'), value_type=float),
                'linear_duration': ParameterValue(
                    LaunchConfiguration('linear_duration'), value_type=float),
                'linear_duration_comp': ParameterValue(
                    LaunchConfiguration('linear_duration_comp'), value_type=float),
            }],
        ),
    ])

    return [
        debug_arg,
        display_arg,
        turn_speed_arg,
        turn_duration_arg,
        turn_duration_comp_left_arg,
        turn_duration_comp_right_arg,
        linear_speed_arg,
        linear_duration_arg,
        linear_duration_comp_arg,
        gesture_control_node,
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
