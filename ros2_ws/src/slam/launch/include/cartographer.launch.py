import os
import tempfile
from ament_index_python.packages import get_package_share_directory

from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    map_frame = LaunchConfiguration('map_frame', default='map').perform(context)
    odom_frame = LaunchConfiguration('odom_frame', default='odom').perform(context)
    base_frame = LaunchConfiguration('base_frame', default='base_footprint').perform(context)
    scan_topic = LaunchConfiguration('scan_topic', default='scan').perform(context)

    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value=use_sim_time)
    map_frame_arg = DeclareLaunchArgument('map_frame', default_value=map_frame)
    odom_frame_arg = DeclareLaunchArgument('odom_frame', default_value=odom_frame)
    base_frame_arg = DeclareLaunchArgument('base_frame', default_value=base_frame)
    scan_topic_arg = DeclareLaunchArgument('scan_topic', default_value=scan_topic)

    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'

    configuration_directory = os.path.join(slam_package_path, 'config')
    configuration_basename = 'cartographer_2d.lua'

    # Frames are placeholders in lua; rewrite a temp copy for this launch.
    # Cartographer still resolves include "map_builder.lua" from its install path.
    lua_source = os.path.join(configuration_directory, configuration_basename)
    with open(lua_source, 'r', encoding='utf-8') as f:
        lua_text = f.read()
    lua_text = lua_text.replace('__MAP_FRAME__', map_frame)
    lua_text = lua_text.replace('__ODOM_FRAME__', odom_frame)
    lua_text = lua_text.replace('__BASE_FRAME__', base_frame)

    runtime_dir = tempfile.mkdtemp(prefix='slam_cartographer_')
    os.makedirs(runtime_dir, exist_ok=True)
    runtime_lua = os.path.join(runtime_dir, configuration_basename)
    with open(runtime_lua, 'w', encoding='utf-8') as f:
        f.write(lua_text)

    # Relative "scan"/"odom" under PushRosNamespace; avoid double-prefix.
    # /tf /map 保持全局；odom 用相对名进命名空间。
    remappings = [
        ('scan', scan_topic),
        ('odom', 'odom'),
        ('tf', '/tf'),
        ('tf_static', '/tf_static'),
        ('map', '/map'),
        ('map_metadata', '/map_metadata'),
        ('map_updates', '/map_updates'),
    ]

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '-configuration_directory', runtime_dir,
            '-configuration_basename', configuration_basename,
        ],
        remappings=remappings,
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'resolution': 0.05},
            {'publish_period_sec': 1.0},
        ],
        remappings=remappings,
    )

    return [
        use_sim_time_arg,
        map_frame_arg,
        odom_frame_arg,
        base_frame_arg,
        scan_topic_arg,
        cartographer_node,
        occupancy_grid_node,
    ]


def generate_launch_description():
    return LaunchDescription([
        OpaqueFunction(function=launch_setup)
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
