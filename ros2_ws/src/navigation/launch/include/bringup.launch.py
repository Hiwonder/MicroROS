import os
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml
from sdk.namespace import robot_namespace, robot_frame, owns_map, map_owner
from launch import LaunchService

from launch_ros.actions import Node
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import (DeclareLaunchArgument, GroupAction, OpaqueFunction,
                            IncludeLaunchDescription, SetEnvironmentVariable, TimerAction,
                            LogInfo)
from launch.launch_description_sources import PythonLaunchDescriptionSource

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        navigation_package_path = get_package_share_directory('navigation')
    else:
        navigation_package_path = '/home/ubuntu/ros2_ws/src/navigation'

    namespace = robot_namespace(context)
    use_namespace = LaunchConfiguration('use_namespace', default='false')
    use_teb = LaunchConfiguration('use_teb', default='false')
    map_yaml_file = LaunchConfiguration('map', default='/home/ubuntu/ros2_ws/src/slam/maps/map_01.yaml')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')
    params_file = LaunchConfiguration('params_file', default=os.path.join(navigation_package_path, 'config/nav2_params.yaml'))
    log_level = LaunchConfiguration('log_level', default='info')

    scan_topic = '/' + namespace + '/scan' if namespace else '/scan'
    use_map_server = owns_map(context)
    if use_map_server:
        local_pub, global_pub, local_upd, global_upd = '1.0', '0.5', '5.0', '1.0'
    else:
        local_pub, global_pub, local_upd, global_upd = '1.0', '0.5', '3.0', '0.5'
    param_rewrites = {
        'use_sim_time': use_sim_time,
        'base_frame_id': robot_frame(context, 'base_footprint'),
        'odom_frame_id': robot_frame(context, 'odom'),
        'robot_base_frame': robot_frame(context, 'base_footprint'),
        'local_costmap.local_costmap.ros__parameters.global_frame': robot_frame(context, 'odom'),
        'behavior_server.ros__parameters.global_frame': robot_frame(context, 'odom'),
        'local_costmap.local_costmap.ros__parameters.voxel_layer.scan.topic': scan_topic,
        'local_costmap.local_costmap.ros__parameters.publish_frequency': local_pub,
        'global_costmap.global_costmap.ros__parameters.publish_frequency': global_pub,
        'local_costmap.local_costmap.ros__parameters.update_frequency': local_upd,
        'global_costmap.global_costmap.ros__parameters.update_frequency': global_upd,
        'default_nav_to_pose_bt_xml': os.path.join(
            navigation_package_path, 'config/navigate_to_pose_w_smoothing.xml'),
    }
    configured_params = RewrittenYaml(
        source_file=params_file, root_key=namespace,
        param_rewrites=param_rewrites, convert_types=True).perform(context)
    remappings = [('tf', '/tf'), ('tf_static', '/tf_static')]


    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Whether to apply a namespace to the navigation stack')

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value='/home/ubuntu/ros2_ws/src/slam/maps/map_01.yaml',
        description='Full path to map yaml file to load')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file', default_value=os.path.join(navigation_package_path, 'config/nav2_params.yaml')
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='log level')

    declare_use_teb_cmd = DeclareLaunchArgument(
        'use_teb', default_value='false',
    )

    declare_map_owner_cmd = DeclareLaunchArgument(
        'map_owner', default_value='',
        description='Who publishes /map; empty → MASTER → this namespace')

    declare_master_name_cmd = DeclareLaunchArgument(
        'master_name', default_value=os.environ.get('MASTER', ''),
        description='Fleet map owner (same on every robot)')

    role_log = LogInfo(msg=[
        f'[bringup] ns={namespace or "/"} map_owner={map_owner(context) or namespace} '
        f'use_map_server={str(use_map_server).lower()}'
    ])

    # 先起容器，再串行装 localization / navigation，避免并发 LoadComposableNodes 只装上前几个
    nav2_container = Node(
        name='nav2_container', namespace='/' + namespace,
        package='rclcpp_components',
        executable='component_container_isolated',
        parameters=[configured_params, {'autostart': autostart}],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
        output='screen',
        respawn=True,
        respawn_delay=3.0)

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_package_path, 'launch/include/localization.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'map': map_yaml_file,
            'use_map_server': str(use_map_server).lower(),
            'use_localization': LaunchConfiguration('use_localization', default='true'),
            'params_file': configured_params,
            'use_sim_time': use_sim_time,
            'use_namespace': use_namespace,
            'autostart': autostart,
            'container_name': 'nav2_container',
        }.items())

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(navigation_package_path, 'launch/include/navigation_base.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_namespace': use_namespace,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': configured_params,
            'use_teb': use_teb,
            'container_name': 'nav2_container',
        }.items())

    bringup_cmd_group = GroupAction([
        nav2_container,
        TimerAction(period=2.0, actions=[localization_launch]),
        TimerAction(period=5.0, actions=[navigation_launch]),
    ])

    return [stdout_linebuf_envvar,
            declare_namespace_cmd,
            declare_use_namespace_cmd,
            declare_map_yaml_cmd,
            declare_use_sim_time_cmd,
            declare_autostart_cmd,
            declare_params_file_cmd,
            declare_log_level_cmd,
            declare_use_teb_cmd,
            declare_map_owner_cmd,
            declare_master_name_cmd,
            role_log,
            bringup_cmd_group]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':
    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
