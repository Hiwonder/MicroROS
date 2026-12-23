import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sdk.namespace import namespace_actions, rewrite_rviz_config, robot_namespace


def launch_setup(context):
    namespace = robot_namespace(context)
    package_path = (get_package_share_directory('navigation')
                    if os.environ.get('need_compile', 'False') == 'True'
                    else '/home/ubuntu/ros2_ws/src/navigation')
    config = LaunchConfiguration('rviz_config', default='navigation_desktop.rviz').perform(context)
    if not os.path.isabs(config):
        config = os.path.join(package_path, 'rviz', config)
    config = rewrite_rviz_config(config, namespace)
    return [Node(package='rviz2', executable='rviz2', name='rviz_navigation',
                 namespace='/' + namespace, arguments=['-d', config], output='screen',
                 remappings=[('tf', '/tf'), ('tf_static', '/tf_static')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value='navigation_desktop.rviz'),
        *namespace_actions(launch_setup),
    ])
