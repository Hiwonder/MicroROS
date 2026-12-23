from sdk.namespace import namespace_actions, robot_namespace, robot_master, rewrite_rviz_config
import os
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction, TimerAction, ExecuteProcess

def launch_setup(context):
    jetauto_description_package_path = get_package_share_directory('microros_description')
    slam_package_path = get_package_share_directory('slam')
    navigation_package_path = get_package_share_directory('navigation')
    large_models_package_path = get_package_share_directory('large_models')
    
    mode = LaunchConfiguration('mode', default=1)
    mode_arg = DeclareLaunchArgument('mode', default_value=mode)
    map_name = LaunchConfiguration('map', default='map_01').perform(context)
    robot_name = robot_namespace(context)
    master_name = robot_master(context)

    map_name_arg = DeclareLaunchArgument('map', default_value=map_name)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_package_path, 'launch/navigation.launch.py')),
        launch_arguments={
            'sim': 'false',
            'map': map_name,
            'robot_name': robot_name,
            'master_name': master_name,
            'use_teb': 'true',
        }.items(),
    )

    navigation_controller_node = Node(
        package='large_models_examples',
        executable='navigation_controller',
        output='screen',
        parameters=[{'map_frame': 'map', 'nav_goal': 'nav_goal'}]
    )

    rviz_cfg = rewrite_rviz_config(
        os.path.join(navigation_package_path, 'rviz/navigation_controller.rviz'),
        robot_name,
    )
    rviz_node = Node(package='rviz2', executable='rviz2',
            arguments=['-d', rviz_cfg],
            output='screen',
            remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
        )

    large_models_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_package_path, 'launch/start.launch.py')),
        launch_arguments={'mode': mode}.items(),
    )

    vllm_navigation_node = Node(
        package='large_models_examples',
        executable='vllm_navigation',
        output='screen',
        parameters=[{'task_start': LaunchConfiguration('task_start', default='true')}],
    )

    task_start_arg = DeclareLaunchArgument('task_start', default_value='true',
                                           description='Enable/disable task execution (true/false)')

    return [
            mode_arg,
            task_start_arg,
            map_name_arg,
            master_name_arg,
            robot_name_arg,
            navigation_launch,
            navigation_controller_node,
            rviz_node,
            large_models_launch,
            vllm_navigation_node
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
