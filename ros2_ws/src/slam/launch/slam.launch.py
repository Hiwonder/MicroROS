import os
from ament_index_python.packages import get_package_share_directory

from launch.conditions import IfCondition
from sdk.namespace import (
    namespace_actions, robot_namespace, robot_master, frame_prefix as ns_frame_prefix,
    require_map_owner,
)
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction, TimerAction

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')

    enable_save = LaunchConfiguration('enable_save', default='false').perform(context)
    slam_method = LaunchConfiguration('slam_method', default='slam_toolbox').perform(context)
    sim = LaunchConfiguration('sim', default='false').perform(context)
    master_name = robot_master(context)
    robot_name = robot_namespace(context)
    require_map_owner(context)

    namespace_arg = DeclareLaunchArgument('namespace', default_value=robot_name)
    start_robot_arg = DeclareLaunchArgument('start_robot', default_value='true')
    map_owner_arg = DeclareLaunchArgument('map_owner', default_value='')
    enable_save_arg = DeclareLaunchArgument('enable_save', default_value=enable_save)
    slam_method_arg = DeclareLaunchArgument('slam_method', default_value=slam_method)
    sim_arg = DeclareLaunchArgument('sim', default_value=sim)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)

    prefix = ns_frame_prefix(context)
    use_sim_time = 'true' if sim == 'true' else 'false'
    map_frame = 'map'
    odom_frame = f'{prefix}odom'
    base_frame = f'{prefix}base_footprint'

    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_package_path, 'launch/include/robot.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_robot', default='true')),
        launch_arguments={
            'sim': sim,
            'master_name': master_name,
            'robot_name': robot_name,
            'namespace': robot_name
        }.items(),
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_package_path, 'launch/include/slam_base.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map_frame': map_frame,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'scan_topic': '/' + prefix + 'scan',
            'enable_save': enable_save
        }.items(),
    )

    cartographer_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_package_path, 'launch/include/cartographer.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map_frame': map_frame,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'scan_topic': '/' + prefix + 'scan',
        }.items(),
    )

    gmapping_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_package_path, 'launch/include/gmapping.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map_frame': map_frame,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
            'scan_topic': '/' + prefix + 'scan',
        }.items(),
    )

    if slam_method == 'slam_toolbox':
        bringup_launch = GroupAction(
            actions=[
                base_launch,
                TimerAction(
                    period=10.0,
                    actions=[slam_launch],
                ),
            ]
        )
    elif slam_method == 'cartographer':
        bringup_launch = GroupAction(
            actions=[
                base_launch,
                TimerAction(
                    period=10.0,
                    actions=[cartographer_launch],
                ),
            ]
        )
    elif slam_method == 'gmapping':
        bringup_launch = GroupAction(
            actions=[
                base_launch,
                TimerAction(
                    period=10.0,
                    actions=[gmapping_launch],
                ),
            ]
        )
    else:
        raise RuntimeError(
            f"Unsupported slam_method='{slam_method}'. "
            "Use slam_toolbox, cartographer, or gmapping."
        )

    return [
        namespace_arg,
        start_robot_arg,
        map_owner_arg,
        enable_save_arg,
        sim_arg,
        master_name_arg,
        robot_name_arg,
        slam_method_arg,
        bringup_launch,
    ]

def generate_launch_description():
    return LaunchDescription(namespace_actions(launch_setup))

if __name__ == '__main__':
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
