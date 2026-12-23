from sdk.namespace import namespace_actions, robot_frame
import os

from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    in_topic = LaunchConfiguration('in_topic', default='esp32_camera/image_compressed')
    out_topic = LaunchConfiguration('out_topic', default='usb_cam/image_raw')
    # Distinct from lidar's lidar_frame_id — do not share launch arg name "frame_id".
    camera_frame_id = LaunchConfiguration('camera_frame_id', default=robot_frame(context, 'usb_cam'))
    max_width = LaunchConfiguration('max_width', default='320')
    max_height = LaunchConfiguration('max_height', default='240')

    in_topic_arg = DeclareLaunchArgument('in_topic', default_value=in_topic)
    out_topic_arg = DeclareLaunchArgument('out_topic', default_value=out_topic)
    camera_frame_id_arg = DeclareLaunchArgument('camera_frame_id', default_value=camera_frame_id)
    max_width_arg = DeclareLaunchArgument('max_width', default_value=max_width)
    max_height_arg = DeclareLaunchArgument('max_height', default_value=max_height)

    node = Node(
        package='peripherals',
        executable='compressed_to_raw',
        name='compressed_to_raw',
        output='screen',
        parameters=[{
            'in_topic': in_topic.perform(context),
            'out_topic': out_topic.perform(context),
            'frame_id': robot_frame(context, camera_frame_id.perform(context)),
            'max_width': int(max_width.perform(context)),
            'max_height': int(max_height.perform(context)),
            # fps=0：不限帧，按压缩流尽量拉满
            'fps': 0.0,
            'reliable': True,
        }],
    )
    return [
        in_topic_arg, out_topic_arg, camera_frame_id_arg,
        max_width_arg, max_height_arg, node,
    ]


def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup),
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
