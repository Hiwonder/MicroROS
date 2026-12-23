from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription, LaunchService
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction

def launch_setup(context):
    mode = LaunchConfiguration('mode', default=1)
    mode_arg = DeclareLaunchArgument('mode', default_value=mode)

    app_package_path = get_package_share_directory('app')
    large_models_path = get_package_share_directory('large_models')

    large_models_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/start.launch.py')),
        launch_arguments={'mode': mode}.items(),
    )

    object_tracking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/object_tracking_node.launch.py')),
        launch_arguments={'debug': 'true'}.items(),
    )

    vllm_color_track_node = Node(
        package='large_models_examples',
        executable='vllm_color_track',
        name='vllm_color_track',
        output='screen',
        parameters=[{'task_start': LaunchConfiguration('task_start', default='true'),
                     'start_app': False}],
    )

    task_start_arg = DeclareLaunchArgument('task_start', default_value='true',
                                           description='Enable/disable task execution (true/false)')

    return [mode_arg,
            task_start_arg,
            large_models_launch,
            object_tracking_launch,
            vllm_color_track_node,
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
