from sdk.namespace import namespace_actions, robot_namespace, robot_master
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, OpaqueFunction, TimerAction

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
        road_network_example_package_path = get_package_share_directory('road_network')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'
        road_network_example_package_path = '/home/ubuntu/ros2_ws/src/road_network'

    sim = LaunchConfiguration('sim', default='false').perform(context)
    map_name = LaunchConfiguration('map', default='map_01').perform(context)
    robot_name = robot_namespace(context)
    master_name = robot_master(context)
    use_teb = LaunchConfiguration('use_teb', default='true').perform(context)
    use_rpp = LaunchConfiguration('use_rpp', default='false').perform(context)

    sim_arg = DeclareLaunchArgument('sim', default_value=sim)
    map_name_arg = DeclareLaunchArgument('map', default_value=map_name)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)
    use_teb_arg = DeclareLaunchArgument('use_teb', default_value=use_teb)
    use_rpp_arg = DeclareLaunchArgument('use_rpp', default_value=use_rpp)

    use_sim_time = 'true' if sim == 'true' else 'false'
    use_namespace = 'true' if robot_name else 'false'
    map_owner_arg = DeclareLaunchArgument('map_owner', default_value='')

    base_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_package_path, 'launch/include/robot.launch.py')),
        launch_arguments={
            'sim': sim,
            'master_name': master_name,
            'robot_name': robot_name,
            'namespace': robot_name,
        }.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(road_network_example_package_path, 'launch/include/bringup.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'map': os.path.join(slam_package_path, 'maps', map_name + '.yaml'),
            'params_file': os.path.join(road_network_example_package_path, 'config', 'nav2_params.yaml'),
            'namespace': robot_name,
            'use_namespace': use_namespace,
            'autostart': 'true',
            'use_teb': use_teb,
            'map_owner': LaunchConfiguration('map_owner', default=''),
            'master_name': master_name,
        }.items(),
    )

    bringup_launch = GroupAction(
     actions=[

         base_launch,
         TimerAction(
             period=10.0,
             actions=[navigation_launch],
         ),
      ]
    )

    return [sim_arg, map_name_arg, master_name_arg, robot_name_arg, use_teb_arg, use_rpp_arg,
            map_owner_arg, bringup_launch]

def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])

if __name__ == '__main__':

    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
