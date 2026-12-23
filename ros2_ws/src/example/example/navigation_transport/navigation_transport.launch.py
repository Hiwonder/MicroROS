from sdk.namespace import namespace_actions, robot_namespace, robot_master, rewrite_rviz_config
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context):
    os.environ.setdefault('need_compile', 'False')
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        example_package_path = get_package_share_directory('example')
        navigation_package_path = get_package_share_directory('navigation')
        automatic_pick_launch_path = os.path.join(example_package_path, 'launch/automatic_pick.launch.py')
    else:
        example_package_path = '/home/ubuntu/ros2_ws/src/example'
        navigation_package_path = '/home/ubuntu/ros2_ws/src/navigation'
        automatic_pick_launch_path = os.path.join(
            example_package_path, 'example/navigation_transport/automatic_pick.launch.py')

    map_name = LaunchConfiguration('map', default='map_01')
    robot_name = robot_namespace(context)
    master_name = robot_master(context)
    target_color = LaunchConfiguration('target_color', default='red')
    enable_display = LaunchConfiguration('enable_display', default='false')
    use_teb = LaunchConfiguration('use_teb', default='false')
    rviz = LaunchConfiguration('rviz', default='true')
    debug = LaunchConfiguration('debug', default='false')

    map_name_arg = DeclareLaunchArgument('map', default_value=map_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    target_color_arg = DeclareLaunchArgument('target_color', default_value=target_color)
    enable_display_arg = DeclareLaunchArgument('enable_display', default_value=enable_display)
    use_teb_arg = DeclareLaunchArgument('use_teb', default_value=use_teb)
    rviz_arg = DeclareLaunchArgument('rviz', default_value=rviz)
    debug_arg = DeclareLaunchArgument(
        'debug', default_value=debug,
        description='If true, automatic_pick calibrates pick pose before picking.')

    automatic_pick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(automatic_pick_launch_path),
        launch_arguments={
            'enable_display': enable_display,
            'target_color': target_color,
            'start_controller': 'false',
            'debug': debug,
        }.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_package_path, 'launch/navigation.launch.py')),
        launch_arguments={
            'sim': 'false',
            'map': map_name,
            'robot_name': robot_name,
            'master_name': master_name,
            'use_teb': use_teb,
        }.items(),
    )

    navigation_transport_node = Node(
        package='example',
        executable='navigation_transport',
        output='screen',
        parameters=[{
            'map_frame': 'map',
            'nav_goal': 'nav_goal',
            'target_color': target_color,
            'pick_node_name': 'automatic_pick',
            'default_nav_goal_job': 'auto',
        }],
    )

    rviz_cfg = rewrite_rviz_config(
        os.path.join(navigation_package_path, 'rviz/navigation_transport.rviz'),
        robot_name,
    )
    rviz_node = Node(package='rviz2', executable='rviz2',
        arguments=['-d', rviz_cfg],
        output='screen',
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
        condition=IfCondition(rviz),
    )

    return [
        map_name_arg,
        robot_name_arg,
        master_name_arg,
        target_color_arg,
        enable_display_arg,
        use_teb_arg,
        rviz_arg,
        debug_arg,
        automatic_pick_launch,
        navigation_launch,
        navigation_transport_node,
        rviz_node,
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
