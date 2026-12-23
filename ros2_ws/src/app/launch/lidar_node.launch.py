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
    debug_param = ParameterValue(LaunchConfiguration('debug'), value_type=bool)
    display = ParameterValue(LaunchConfiguration('display'), value_type=bool)

    if compiled == 'True':
        controller_package_path = get_package_share_directory('controller')
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'

    lidar_controller_node = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
            condition=IfCondition(debug),
        ),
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
        Node(
            package='app',
            executable='lidar_controller',
            output='screen',
            parameters=[{
                'debug': debug_param,
                'display': display,
            }],
        ),
    ])

    return [
        debug_arg,
        display_arg,
        lidar_controller_node,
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
