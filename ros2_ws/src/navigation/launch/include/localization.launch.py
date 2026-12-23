from sdk.namespace import normalize_name
from launch import LaunchService
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, OpaqueFunction

# 多机 DDS 抖动时默认 4s bond 会误杀节点；0 关闭。respawn 防止 map/amcl 进程被挤死后不回来。
_LIFECYCLE_EXTRAS = {
    'bond_timeout': 0.0,
    'attempt_respawn_reconnection': True,
}


def launch_setup(context):

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file').perform(context)
    ns = normalize_name(namespace.perform(context))
    ns_prefix = '/' + ns if ns else ''

    use_map_server = LaunchConfiguration('use_map_server', default='true').perform(context).lower() == 'true'
    use_localization = LaunchConfiguration('use_localization', default='true').perform(context).lower() == 'true'

    if not use_map_server and not use_localization:
        return []

    remappings = [('tf', '/tf'), ('tf_static', '/tf_static'), ('map', '/map')]

    actions = [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('map', description='Full path to map yaml file to load'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'params_file',
            default_value='/home/ubuntu/ros2_ws/src/navigation/config/nav2_params.yaml'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('container_name', default_value='nav2_container'),
        DeclareLaunchArgument('use_map_server', default_value='true'),
        DeclareLaunchArgument('use_localization', default_value='true'),
    ]

    if use_map_server:
        actions.extend([
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                namespace=ns_prefix,
                output='screen',
                respawn=True,
                respawn_delay=2.0,
                parameters=[
                    params_file,
                    {
                        'use_sim_time': use_sim_time,
                        'yaml_filename': map_yaml_file.perform(context),
                        'topic_name': '/map',
                        'frame_id': 'map',
                    },
                ],
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_map',
                namespace=ns_prefix,
                output='screen',
                respawn=True,
                respawn_delay=2.0,
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': ['map_server'],
                    **_LIFECYCLE_EXTRAS,
                }],
            ),
        ])

    # AMCL 也独立：避免跟 nav2_container 同生共死导致 map→odom TF 断
    if use_localization:
        actions.extend([
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                namespace=ns_prefix,
                output='screen',
                respawn=True,
                respawn_delay=2.0,
                parameters=[params_file, {'use_sim_time': use_sim_time}],
                remappings=remappings,
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                namespace=ns_prefix,
                output='screen',
                respawn=True,
                respawn_delay=2.0,
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': autostart,
                    'node_names': ['amcl'],
                    **_LIFECYCLE_EXTRAS,
                }],
            ),
        ])

    return actions

def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function = launch_setup)
    ])

if __name__ == '__main__':

    ld = generate_launch_description()

    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
