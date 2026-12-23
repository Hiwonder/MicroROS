from sdk.namespace import (
    namespace_actions, robot_master, robot_namespace, rewrite_rviz_config,
)
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        large_models_path = get_package_share_directory('large_models')
        road_network_path = get_package_share_directory('road_network')
        factory_share = get_package_share_directory('factory_scene')
        pick_config_path = os.path.join(factory_share, 'config', 'pick_config.yaml')
        locations_path = os.path.join(factory_share, 'config', 'factory_locations.yaml')
        rviz_config_path = os.path.join(factory_share, 'config', 'factory_scene.rviz')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        large_models_path = '/home/ubuntu/ros2_ws/src/large_models/large_models'
        road_network_path = '/home/ubuntu/ros2_ws/src/road_network'
        pick_config_path = '/home/ubuntu/ros2_ws/src/factory_scene/config/pick_config.yaml'
        locations_path = '/home/ubuntu/ros2_ws/src/factory_scene/config/factory_locations.yaml'
        rviz_config_path = '/home/ubuntu/ros2_ws/src/factory_scene/config/factory_scene.rviz'

    pick_debug = LaunchConfiguration('pick_debug', default='false')
    place_debug = LaunchConfiguration('place_debug', default='false')
    pick_display = LaunchConfiguration('pick_display', default='false')
    use_llm = LaunchConfiguration('use_llm', default='true')
    map_name = LaunchConfiguration('map', default='map_01')
    file_name = LaunchConfiguration('file_name', default='road_network_factory')

    pick_debug_arg = DeclareLaunchArgument('pick_debug', default_value=pick_debug)
    place_debug_arg = DeclareLaunchArgument('place_debug', default_value=place_debug)
    pick_display_arg = DeclareLaunchArgument('pick_display', default_value=pick_display)
    use_llm_arg = DeclareLaunchArgument('use_llm', default_value=use_llm)
    map_arg = DeclareLaunchArgument('map', default_value=map_name)
    file_name_arg = DeclareLaunchArgument('file_name', default_value=file_name)

    pick_debug_on = pick_debug.perform(context).strip().lower() in ('true', '1', 'yes', 'on')
    place_debug_on = place_debug.perform(context).strip().lower() in ('true', '1', 'yes', 'on')
    pick_display_on = pick_display.perform(context).strip().lower() in ('true', '1', 'yes', 'on')

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/agent_process.launch.py')),
        launch_arguments={'start_camera': 'false'}.items(),
        condition=IfCondition(use_llm),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/tts_node.launch.py')),
        condition=IfCondition(use_llm),
    )

    road_network_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(road_network_path, 'launch/road_network.launch.py')),
        launch_arguments={
            'map': map_name,
            'file_name': file_name,
            'use_rviz': 'false',
            'master_name': robot_master(context),
            'use_yolo_detect': 'false',
        }.items(),
    )

    rviz_config = rewrite_rviz_config(rviz_config_path, robot_namespace(context))
    factory_rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_factory_scene',
        arguments=['-d', rviz_config],
        output='screen',
        additional_env={'LIBGL_ALWAYS_SOFTWARE': '1', 'SVGA_VGPU10': '0'},
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
    )

    pick_place_node = Node(
        package='factory_scene',
        executable='pick_place_node',
        name='factory_pick_place',
        output='screen',
        parameters=[{
            'debug': pick_debug_on,
            'place_debug': place_debug_on,
            'display': pick_display_on,
            'config_path': pick_config_path,
            'verify_pick': True,
        }],
    )

    llm_action_node = Node(
        package='factory_scene',
        executable='llm_action_node',
        name='factory_llm_tool',
        output='screen',
        parameters=[{
            'locations_path': locations_path,
        }],
        condition=IfCondition(use_llm),
    )

    return [
        pick_debug_arg,
        place_debug_arg,
        pick_display_arg,
        use_llm_arg,
        map_arg,
        file_name_arg,
        compressed_to_raw_launch,
        agent_process_launch,
        tts_node_launch,
        factory_rviz_node,
        road_network_launch,
        pick_place_node,
        llm_action_node,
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
