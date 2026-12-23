from nav2_common.launch import RewrittenYaml
from sdk.namespace import namespace_actions, robot_namespace, normalize_name
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction

def launch_setup(context):

    compiled = os.environ.get('need_compile', 'False')

    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
        road_network_example_package_path = get_package_share_directory('road_network')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'
        road_network_example_package_path = '/home/ubuntu/ros2_ws/src/road_network'

    use_namespace = LaunchConfiguration('use_namespace').perform(context)
    use_teb = LaunchConfiguration('use_teb', default='true').perform(context)
    use_rpp = LaunchConfiguration('use_rpp', default='false').perform(context)
    nav2_controller_file = LaunchConfiguration('nav2_controller_param')
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    container_name = LaunchConfiguration('container_name')
    container_name_full = '/' + '/'.join(filter(None, [
        robot_namespace(context),
        normalize_name(LaunchConfiguration('container_name', default='nav2_container').perform(context)),
    ]))

    lifecycle_nodes = ['controller_server',
                       'smoother_server',
                       'planner_server',
                       'behavior_server',
                       'bt_navigator',
                       'waypoint_follower',
                       'velocity_smoother']

    remappings = [('tf', '/tf'), ('tf_static', '/tf_static'), ('map', '/map')]

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(road_network_example_package_path, 'config/nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name', default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace', default_value='false')

    controller_param = os.path.join(road_network_example_package_path, 'config/nav2_controller_rpp.yaml')
    controller_param = RewrittenYaml(source_file=controller_param, root_key=robot_namespace(context),
                                    param_rewrites={}, convert_types=True)

    load_composable_nodes = LoadComposableNodes(
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_controller',
                namespace='/' + robot_namespace(context),
                plugin='nav2_controller::ControllerServer',
                name='controller_server',
                parameters=[controller_param],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
            ComposableNode(
                package='nav2_smoother',
                namespace='/' + robot_namespace(context),
                plugin='nav2_smoother::SmootherServer',
                name='smoother_server',
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_planner',
                namespace='/' + robot_namespace(context),
                plugin='nav2_planner::PlannerServer',
                name='planner_server',
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_behaviors',
                namespace='/' + robot_namespace(context),
                plugin='behavior_server::BehaviorServer',
                name='behavior_server',
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_bt_navigator',
                namespace='/' + robot_namespace(context),
                plugin='nav2_bt_navigator::BtNavigator',
                name='bt_navigator',
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_waypoint_follower',
                namespace='/' + robot_namespace(context),
                plugin='nav2_waypoint_follower::WaypointFollower',
                name='waypoint_follower',
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_velocity_smoother',
                namespace='/' + robot_namespace(context),
                plugin='nav2_velocity_smoother::VelocitySmoother',
                name='velocity_smoother',
                parameters=[params_file],
                remappings=remappings +
                           [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'controller/cmd_vel')]),
            ComposableNode(
                package='nav2_lifecycle_manager',
                namespace='/' + robot_namespace(context),
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_navigation',
                parameters=[{'use_sim_time': use_sim_time,
                             'autostart': autostart,
                             'node_names': lifecycle_nodes,
                             'bond_timeout': 0.0,
                             'attempt_respawn_reconnection': True}]),
        ],
    )

    return [stdout_linebuf_envvar,
            declare_namespace_cmd,
            declare_use_namespace_cmd,
            declare_use_sim_time_cmd,
            declare_params_file_cmd,
            declare_autostart_cmd,
            declare_container_name_cmd,
            load_composable_nodes]

def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])

if __name__ == '__main__':

    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
