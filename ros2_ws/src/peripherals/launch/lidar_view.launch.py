from sdk.namespace import (
    namespace_actions, frame_prefix as namespace_frame_prefix,
    robot_namespace, rewrite_rviz_config,
)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        description_path = get_package_share_directory('microros_description')
        peripherals_path = get_package_share_directory('peripherals')
    else:
        description_path = '/home/ubuntu/ros2_ws/src/simulations/microros_description'
        peripherals_path = '/home/ubuntu/ros2_ws/src/peripherals'

    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_path, 'launch/robot_description.launch.py')),
        launch_arguments={
            'frame_prefix': namespace_frame_prefix(context),
            'use_gui': 'false',
            'use_rviz': 'false',
            'use_sim_time': 'false',
        }.items())

    lidar_filter_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_path, 'launch/lidar_filter.launch.py')),
    )

    rviz_config = rewrite_rviz_config(
        os.path.join(peripherals_path, 'rviz/lidar_view.rviz'),
        robot_namespace(context),
        prefix_fixed_frame=True,
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='lidar_view_rviz',
        output='screen',
        arguments=['-d', rviz_config],
    )

    return [
        robot_description_launch,
        lidar_filter_launch,
        rviz_node,
    ]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
