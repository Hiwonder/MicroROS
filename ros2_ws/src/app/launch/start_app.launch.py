from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def _unscoped_launch_description():
    app_package_path = get_package_share_directory('app')

    gesture_control_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/gesture_control_node.launch.py')
        )
    )

    line_following_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/line_following_node.launch.py')
        )
    )

    line_infrared_following_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/line_infrared_following_node.launch.py')
        )
    )

    object_tracking_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/object_tracking_node.launch.py')
        )
    )

    lidar_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/lidar_node.launch.py')
        )
    )

    qrcode_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(app_package_path, 'launch/qrcode.launch.py')
        )
    )

    return LaunchDescription([
        gesture_control_node_launch,
        object_tracking_node_launch,
        line_following_node_launch,
        line_infrared_following_node_launch,
        lidar_node_launch,
        # qrcode_launch,
    ])

def generate_launch_description():
    return LaunchDescription(namespace_actions(lambda context: list(_unscoped_launch_description().entities)))

if __name__ == '__main__':
    ld = generate_launch_description()

    from launch import LaunchService
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
