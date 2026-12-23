import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchService
from sdk.namespace import namespace_actions, robot_namespace, robot_frame
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    sim = LaunchConfiguration('sim', default='false').perform(context)
    use_joy = LaunchConfiguration('use_joy', default='false').perform(context)
    master_name = LaunchConfiguration('master_name', default='').perform(context)
    robot_name = LaunchConfiguration('robot_name', default='').perform(context)
    enable_lidar_filter = LaunchConfiguration('enable_lidar_filter', default='true')

    sim_arg = DeclareLaunchArgument('sim', default_value=sim)
    master_name_arg = DeclareLaunchArgument('master_name', default_value=master_name)
    robot_name_arg = DeclareLaunchArgument('robot_name', default_value=robot_name)
    use_joy_arg = DeclareLaunchArgument('use_joy', default_value=use_joy)
    enable_lidar_filter_arg = DeclareLaunchArgument(
        'enable_lidar_filter', default_value=enable_lidar_filter)

    use_sim_time = 'true' if sim == 'true' else 'false'

    namespace = robot_namespace(context)
    odom_frame = robot_frame(context, 'odom')
    base_frame = robot_frame(context, 'base_footprint')

    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
        controller_package_path = get_package_share_directory('controller')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_package_path, 'launch/controller.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'namespace': namespace,
            'odom_frame': odom_frame,
            'base_frame': base_frame,
        }.items()
    )

    lidar_filter_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/lidar_filter.launch.py')),
        condition=IfCondition(enable_lidar_filter),
        launch_arguments={'namespace': namespace}.items(),
    )

    teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/teleop_key_control.launch.py')),
        condition=IfCondition(use_joy),
        launch_arguments={'namespace': namespace}.items(),
    )

    return [
        sim_arg,
        master_name_arg,
        robot_name_arg,
        use_joy_arg,
        enable_lidar_filter_arg,
        controller_launch,
        lidar_filter_launch,
        teleop_launch,
    ]

def generate_launch_description():
    return LaunchDescription(namespace_actions(launch_setup))

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
