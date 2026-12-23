import os
from ament_index_python.packages import get_package_share_directory

from launch.conditions import IfCondition
from sdk.namespace import namespace_actions, robot_namespace, robot_master
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction, TimerAction

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
        navigation_package_path = get_package_share_directory('navigation')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'
        navigation_package_path = '/home/ubuntu/ros2_ws/src/navigation'

    sim = LaunchConfiguration('sim', default='false').perform(context)
    map_name = LaunchConfiguration('map', default='map_01').perform(context)
    robot_name = robot_namespace(context)
    master_name = robot_master(context)

    use_teb = LaunchConfiguration('use_teb', default='false').perform(context)
    namespace_arg = DeclareLaunchArgument('namespace', default_value=robot_name)
    start_robot_arg = DeclareLaunchArgument('start_robot', default_value='true')
    map_owner_arg = DeclareLaunchArgument('map_owner', default_value='')
    localization_arg = DeclareLaunchArgument('use_localization', default_value='true')
    sim_arg = DeclareLaunchArgument('sim', default_value=sim)
    map_name_arg = DeclareLaunchArgument('map', default_value=map_name)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)
    use_teb_arg = DeclareLaunchArgument('use_teb', default_value=use_teb)

    use_sim_time = 'true' if sim == 'true' else 'false'
    use_namespace = 'true' if robot_name else 'false'
    ns = robot_name

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_package_path, 'launch/include/robot.launch.py')),
        condition=IfCondition(LaunchConfiguration('start_robot', default='true')),
        launch_arguments={
            'sim': sim,
            'master_name': master_name,
            'robot_name': robot_name,
            'namespace': robot_name
        }.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_package_path, 'launch/include/bringup.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': map_name if os.path.isabs(map_name) else os.path.join(
                slam_package_path, 'maps', map_name if map_name.endswith('.yaml') else map_name + '.yaml'),
            'use_localization': LaunchConfiguration('use_localization', default='true'),
            'params_file': os.path.join(navigation_package_path, 'config', 'nav2_params.yaml'),
            'namespace': ns,
            'use_namespace': use_namespace,
            'autostart': 'true',
            'use_teb': use_teb,
            'map_owner': LaunchConfiguration('map_owner', default=''),
            'master_name': master_name,
        }.items(),
    )

    actions = [base_launch, TimerAction(period=10.0, actions=[navigation_launch])]
    bringup_launch = GroupAction(actions=actions)

    return [namespace_arg, start_robot_arg, map_owner_arg, localization_arg, sim_arg, map_name_arg, master_name_arg, robot_name_arg, use_teb_arg, bringup_launch]

def generate_launch_description():
    return LaunchDescription(namespace_actions(launch_setup))

if __name__ == '__main__':

    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
