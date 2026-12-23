import os
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml
from sdk.namespace import normalize_name
from launch_ros.descriptions import ParameterFile
from launch import LaunchService
from launch import LaunchDescription
from launch_ros.actions import LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction

def launch_setup(context):

    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        navigation_package_path = get_package_share_directory('navigation')
    else:
        navigation_package_path = '/home/ubuntu/ros2_ws/src/navigation'

    use_namespace = LaunchConfiguration('use_namespace').perform(context)
    use_teb = LaunchConfiguration('use_teb', default='false').perform(context)
    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    container_name = LaunchConfiguration('container_name')
    ns = normalize_name(namespace.perform(context))
    cname = normalize_name(container_name.perform(context))
    container_name_full = f'/{ns}/{cname}' if ns else f'/{cname}'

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
        default_value=os.path.join(navigation_package_path, 'config/nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_container_name_cmd = DeclareLaunchArgument(
        'container_name', default_value='nav2_container',
        description='the name of conatiner that nodes will load in if use composition')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace', default_value='false')

    declare_use_teb_cmd = DeclareLaunchArgument(
        'use_teb', default_value='false')

    if use_teb == 'true':
        controller_param = os.path.join(navigation_package_path, 'config/nav2_controller_teb.yaml')
    else:
        controller_param = os.path.join(navigation_package_path, 'config/nav2_controller_dwb.yaml')

    controller_param = ParameterFile(RewrittenYaml(
        source_file=controller_param, root_key=ns,
        param_rewrites={'use_sim_time': use_sim_time}, convert_types=True))

    load_composable_nodes = LoadComposableNodes(
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_controller',
                plugin='nav2_controller::ControllerServer',
                name='controller_server', namespace='/' + ns,
                parameters=[controller_param],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
            ComposableNode(
                package='nav2_smoother',
                plugin='nav2_smoother::SmootherServer',
                name='smoother_server', namespace='/' + ns,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_planner',
                plugin='nav2_planner::PlannerServer',
                name='planner_server', namespace='/' + ns,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_behaviors',
                plugin='behavior_server::BehaviorServer',
                name='behavior_server', namespace='/' + ns,
                parameters=[params_file],
                remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
            ComposableNode(
                package='nav2_bt_navigator',
                plugin='nav2_bt_navigator::BtNavigator',
                name='bt_navigator', namespace='/' + ns,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_waypoint_follower',
                plugin='nav2_waypoint_follower::WaypointFollower',
                name='waypoint_follower', namespace='/' + ns,
                parameters=[params_file],
                remappings=remappings),
            ComposableNode(
                package='nav2_velocity_smoother',
                plugin='nav2_velocity_smoother::VelocitySmoother',
                name='velocity_smoother', namespace='/' + ns,
                parameters=[params_file],
                remappings=remappings +
                           [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'controller/cmd_vel')]),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_navigation', namespace='/' + ns,
                # bond_timeout=0：多机 discovery 抖动时不要误杀导航栈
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
            declare_use_teb_cmd,
            load_composable_nodes]

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':

    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
