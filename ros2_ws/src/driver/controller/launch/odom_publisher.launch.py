from sdk.namespace import namespace_actions, frame_prefix as namespace_frame_prefix, robot_frame
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    base_frame = robot_frame(context, LaunchConfiguration('base_frame', default='base_footprint').perform(context))
    odom_frame = robot_frame(context, LaunchConfiguration('odom_frame', default='odom').perform(context))
    frame_prefix = LaunchConfiguration('frame_prefix', default=namespace_frame_prefix(context))
    publish_as_odom = LaunchConfiguration('publish_as_odom', default='false')
    publish_tf = LaunchConfiguration('publish_tf', default='false')

    if compiled == 'True':
        description_path = get_package_share_directory('microros_description')
        controller_path = get_package_share_directory('controller')
        robot_controller_path = get_package_share_directory('ros_robot_controller')
    else:
        description_path = '/home/ubuntu/ros2_ws/src/simulations/microros_description'
        controller_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        robot_controller_path = '/home/ubuntu/ros2_ws/src/driver/ros_robot_controller'
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_path, 'launch/robot_description.launch.py')),
        launch_arguments={
            'frame_prefix': frame_prefix,
            'use_sim_time': 'false',
            'use_rviz': 'false',
            'use_gui': 'false',
        }.items())

    robot_controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(robot_controller_path, 'launch/ros_robot_controller.launch.py')),
    )

    as_odom = publish_as_odom.perform(context).lower() in ('true', '1', 'yes')
    do_tf = publish_tf.perform(context).lower() in ('true', '1', 'yes')
    remappings = [('odom_raw', 'odom')] if as_odom else []

    odom_publisher_node = Node(
        package='controller',
        executable='odom_publisher',
        name='odom_publisher',
        output='screen',
        parameters=[
            os.path.join(controller_path, 'config/calibrate_params.yaml'),
            {
                'base_frame_id': base_frame,
                'odom_frame_id': odom_frame,
                'pub_odom_topic': True,
                'publish_tf': do_tf,
            },
        ],
        remappings=remappings,
    )

    return [
        robot_description_launch,
        robot_controller_launch,
        odom_publisher_node,
    ]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
