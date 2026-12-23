from sdk.namespace import namespace_actions, robot_master
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    llm_agent_progress_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('large_models_examples'),
                'large_models_examples/function_calling/llm_agent_progress.launch.py'
            )
        ),
        launch_arguments={
            'function': LaunchConfiguration('function', default='road_network'),
            'debug': LaunchConfiguration('debug', default='true'),
            'enable_display': LaunchConfiguration('enable_display', default='true'),
            'display': LaunchConfiguration('display', default='true'),
        }.items(),
    )

    road_network_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('road_network'),
                'launch/road_network.launch.py'
            )
        ),
        launch_arguments={
            'map': LaunchConfiguration('map', default='map_01'),
            'file_name': LaunchConfiguration('file_name', default='road_network'),
            'use_rviz': LaunchConfiguration('use_rviz', default='true'),
            'master_name': robot_master(context),
            'use_yolo_detect': LaunchConfiguration('use_yolo_detect', default='false'),
        }.items(),
    )

    return [
        llm_agent_progress_launch,
        road_network_launch,
    ]


def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])
