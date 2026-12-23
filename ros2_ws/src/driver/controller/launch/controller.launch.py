from sdk.namespace import namespace_actions, robot_frame
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    enable_odom = LaunchConfiguration('enable_odom', default='true')

    enable_imu = LaunchConfiguration('enable_imu', default='true')
    base_frame = robot_frame(context, LaunchConfiguration('base_frame', default='base_footprint').perform(context))
    odom_frame = robot_frame(context, LaunchConfiguration('odom_frame', default='odom').perform(context))

    if compiled == 'True':
        controller_path = get_package_share_directory('controller')
        peripherals_path = get_package_share_directory('peripherals')
        servo_controller_path = get_package_share_directory('servo_controller')
    else:
        controller_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_path = '/home/ubuntu/ros2_ws/src/peripherals'
        servo_controller_path = '/home/ubuntu/ros2_ws/src/driver/servo_controller'
    ekf_file = 'ekf.yaml'

    odom_publisher_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(controller_path, 'launch/odom_publisher.launch.py')),
        launch_arguments={
            'base_frame': base_frame,
            'odom_frame': odom_frame,
        }.items())

    imu_filter_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_path, 'launch/imu_filter.launch.py')),
        condition=IfCondition(enable_imu),
    )

    servo_controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(servo_controller_path, 'launch/servo_controller.launch.py')),
        condition=IfCondition(LaunchConfiguration('enable_servo_controller', default='true')),
    )

    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(controller_path, 'config', ekf_file),
            {'use_sim_time': use_sim_time,
             'map_frame': 'map', 'odom_frame': odom_frame,
             'world_frame': odom_frame, 'base_link_frame': base_frame},
        ],
        remappings=[
            ('odometry/filtered', 'odom'),
        ],
        additional_env={
            'LD_LIBRARY_PATH': (
                '/home/ubuntu/ros2_ws/src/driver/controller/src/libs'
                ':/opt/ros/humble/lib'
                ':/opt/ros/humble/lib/x86_64-linux-gnu'
            ),
        },
        condition=IfCondition(enable_odom),
    )

    return [
        odom_publisher_launch,
        imu_filter_launch,
        servo_controller_launch,
        ekf_filter_node,
    ]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
