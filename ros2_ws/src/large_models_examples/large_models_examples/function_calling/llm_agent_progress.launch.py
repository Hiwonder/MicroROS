from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription, LaunchService
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction

def launch_setup(context, *args, **kwargs):
    function = LaunchConfiguration('function', default='default').perform(context)
    function_mode_arg = DeclareLaunchArgument('function', default_value=function)

    conf = LaunchConfiguration('conf', default='0.45')
    conf_arg = DeclareLaunchArgument('conf', default_value=conf)

    mode = LaunchConfiguration('mode', default='1')
    mode_arg = DeclareLaunchArgument('mode', default_value=mode)

    interruption = LaunchConfiguration('interruption', default='false')
    interruption_arg = DeclareLaunchArgument('interruption', default_value=interruption)

    debug = LaunchConfiguration('debug', default='true')
    debug_arg = DeclareLaunchArgument('debug', default_value=debug)

    enable_display = LaunchConfiguration('enable_display', default='true')
    enable_display_arg = DeclareLaunchArgument('enable_display', default_value=enable_display)

    display = LaunchConfiguration('display', default='true')
    display_arg = DeclareLaunchArgument('display', default_value=display)

    # 无麦克风：不启 vocal_detect；对话用话题发布
    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/agent_process.launch.py')),
        condition=IfCondition(debug),
        launch_arguments={'start_camera': 'false'}.items(),
    )

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('peripherals'), 'launch/compressed_to_raw.launch.py')),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('large_models'), 'launch/tts_node.launch.py')),
        condition=IfCondition(debug),
    )

    control_executable = 'road_network_tool' if function == 'road_network' else 'llm_control'
    llm_control_node = Node(
        package='large_models_examples',
        executable=control_executable,
        output='screen',
        parameters=[{
            'debug': debug,
            'enable_display': enable_display,
            'display': display,
        }],
    )

    return [
        function_mode_arg,
        conf_arg,
        mode_arg,
        interruption_arg,
        debug_arg,
        enable_display_arg,
        display_arg,
        tts_node_launch,
        compressed_to_raw_launch,
        agent_process_launch,
        llm_control_node,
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
