from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription, LaunchService
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction

def launch_setup(context):

    interruption = LaunchConfiguration('interruption', default='false')
    interruption_arg = DeclareLaunchArgument('interruption', default_value=interruption)

    debug = LaunchConfiguration('debug', default='true')
    debug_arg = DeclareLaunchArgument('debug', default_value=debug)

    task_start = LaunchConfiguration('task_start', default='false')

    large_models_path = get_package_share_directory('large_models')

    peripherals_path = get_package_share_directory('peripherals')

    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/agent_process.launch.py')),
        condition=IfCondition(debug),
        launch_arguments={'start_camera': 'false'}.items(),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_path, 'launch/compressed_to_raw.launch.py')),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/tts_node.launch.py')),
        condition=IfCondition(debug),
    )

    app_cfg = {'task_start': task_start, 'start_app': True}
    apps = [
        ('llm_chat',           'llm_chat'),
        ('llm_control_move',   'llm_control_move',   {'interruption': interruption}),
        ('llm_visual_patrol', 'llm_visual_patrol'),
        ('vllm_track',         'vllm_color_track'),
        ('vllm_with_camera',   'vllm_with_camera'),
        ('llm_weather',        'llm_weather'),
    ]
    app_nodes = []
    for node_name, executable, *extra in apps:
        params = dict(app_cfg)
        if extra:
            params.update(extra[0])
        app_nodes.append(Node(
            package='large_models_examples', executable=executable, name=node_name,
            output='screen', parameters=[params],
        ))

    controller_node = Node(
        package='large_models_examples', executable='lm_app', name='lm_app', output='screen')

    debug_launches = []
    if debug.perform(context).lower() == 'true':
        controller_path = get_package_share_directory('controller')
        debug_launches = [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(controller_path, 'launch/controller.launch.py'))),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(peripherals_path, 'launch/lidar.launch.py'))),
        ]

    return [
        interruption_arg,
        debug_arg,
        agent_process_launch,
        compressed_to_raw_launch,
        tts_node_launch,
        *debug_launches,
        *app_nodes,
        controller_node,
    ]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
