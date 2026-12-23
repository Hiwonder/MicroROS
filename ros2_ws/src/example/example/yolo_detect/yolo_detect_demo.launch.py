from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'

    conf = LaunchConfiguration('conf', default='0.5').perform(context)
    conf_arg = DeclareLaunchArgument('conf', default_value=conf)

    model_name = LaunchConfiguration('model_name', default='yolo26n').perform(context)
    model_name_arg = DeclareLaunchArgument('model_name', default_value=model_name)

    model_size = LaunchConfiguration('model_size', default='0').perform(context)
    model_size_arg = DeclareLaunchArgument('model_size', default_value=model_size)

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
    )

    yolo_node = Node(
        package='example',
        executable='yolo_detect_demo',
        name='yolo_detect_demo',
        parameters=[
            {'start': True},
            {'model_name': model_name},
            {'conf_threshold': float(conf)},
            {'model_size': int(model_size)},
        ],
        output='screen',
    )

    return [
        conf_arg,
        model_name_arg,
        model_size_arg,
        compressed_to_raw_launch,
        yolo_node,
    ]

def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
