from sdk.namespace import namespace_actions
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        controller_path = get_package_share_directory('controller')
    else:
        controller_path = '/home/ubuntu/ros2_ws/src/driver/controller'

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_path, 'launch/controller.launch.py')),
    )

    calibrate_angular_node = Node(
        package='calibration',
        executable='calibrate_angular',
        name='calibrate_angular',
        output='screen',
    )

    calibrate_rqt_reconfigure_node = Node(
        package='rqt_reconfigure',
        executable='rqt_reconfigure',
        name='calibrate_rqt_reconfigure',
        output='screen',
    )

    return [
        controller_launch,
        calibrate_angular_node,
        calibrate_rqt_reconfigure_node,
    ]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
