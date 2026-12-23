import os
import subprocess
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from sdk.namespace import normalize_name

def _split_namespaces(raw):
    namespaces = [normalize_name(part) for part in raw.replace(',', ' ').split()]
    return [ns for ns in namespaces if ns]


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False') == 'True'
    package_path = (get_package_share_directory('navigation')
                    if compiled
                    else '/home/ubuntu/ros2_ws/src/navigation')

    namespaces = _split_namespaces(
        LaunchConfiguration('namespaces', default='robot_1,robot_2').perform(context))
    if len(namespaces) < 2:
        raise ValueError('namespaces must list at least two robots, e.g. namespaces:=robot_1,robot_2')

    output = LaunchConfiguration('output', default='').perform(context).strip()
    if not output:
        output = '/tmp/navigation_dual_{}.rviz'.format('_'.join(namespaces))

    template = LaunchConfiguration(
        'rviz_config', default='navigation_desktop.rviz').perform(context)
    if not os.path.isabs(template):
        template = os.path.join(package_path, 'rviz', template)

    tool = os.path.join(package_path, 'tools', 'make_dual_rviz.py')
    if not os.path.exists(tool):
        tool = '/home/ubuntu/ros2_ws/src/navigation/tools/make_dual_rviz.py'
    subprocess.run([sys.executable, tool, template, output, *namespaces], check=True)

    rviz_namespace = normalize_name(
        LaunchConfiguration('rviz_namespace', default='').perform(context)) or namespaces[0]
    return [Node(package='rviz2', executable='rviz2', name='rviz_navigation',
                 namespace='/' + rviz_namespace, arguments=['-d', output], output='screen',
                 remappings=[('tf', '/tf'), ('tf_static', '/tf_static')])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz_config', default_value='navigation_desktop.rviz'),
        DeclareLaunchArgument('namespaces', default_value='robot_1,robot_2'),
        DeclareLaunchArgument('output', default_value=''),
        DeclareLaunchArgument('rviz_namespace', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])


if __name__ == '__main__':
    ls = LaunchService()
    ls.include_launch_description(generate_launch_description())
    ls.run()
