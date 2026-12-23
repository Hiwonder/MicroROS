import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sdk.namespace import robot_namespace, namespace_actions, rewrite_rviz_config


def launch_setup(context):
    namespace = robot_namespace(context)
    compiled = os.environ.get('need_compile', 'False')
    rviz_config = LaunchConfiguration('rviz_config', default='slam.rviz').perform(context)
    map_dir = LaunchConfiguration(
        'map_dir', default='/home/ubuntu/ros2_ws/src/slam/maps').perform(context)
    map_name = LaunchConfiguration('map_name', default='map_01').perform(context)

    if compiled == 'True':
        slam_package_path = get_package_share_directory('slam')
    else:
        slam_package_path = '/home/ubuntu/ros2_ws/src/slam'

    rviz_path = rviz_config
    if not os.path.isabs(rviz_path):
        rviz_path = os.path.join(slam_package_path, 'rviz', rviz_path)
    rviz_config = rewrite_rviz_config(rviz_path, namespace)

    # 接管 RViz「Save Map」：空名称 → map_01，目录固定到 maps
    # 需配合 slam.launch.py enable_save:=false（现已默认 false）
    map_save_node = Node(
        package='slam',
        executable='map_save',
        name='map_save_node',
        output='screen',
        parameters=[{
            'map_dir': map_dir,
            'map_name': map_name,
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_slam',
        output='screen',
        arguments=['-d', rviz_config],
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
    )

    return [map_save_node, rviz_node]


def generate_launch_description():
    return LaunchDescription(namespace_actions(launch_setup))


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
