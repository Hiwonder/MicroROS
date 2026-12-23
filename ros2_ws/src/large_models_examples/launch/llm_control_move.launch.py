from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument

def launch_setup(context):
    mode = LaunchConfiguration('mode', default=1)
    mode_arg = DeclareLaunchArgument('mode', default_value=mode)

    controller_package_path = get_package_share_directory('controller')
    large_models_package_path = get_package_share_directory('large_models')

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
    )

    large_models_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_package_path, 'launch/start.launch.py')),
        launch_arguments={'mode': mode}.items(),
    )

    task_start = LaunchConfiguration('task_start', default='true')

    llm_control_move_node = Node(
        package='large_models_examples',
        executable='llm_control_move',
        output='screen',
        parameters=[{'task_start': task_start}]
    )

    task_start_arg = DeclareLaunchArgument('task_start', default_value='true',
                                           description='Enable/disable task execution (true/false)')

    return [mode_arg,
            task_start_arg,
            controller_launch,
            large_models_launch,
            llm_control_move_node,
            ]

def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])

