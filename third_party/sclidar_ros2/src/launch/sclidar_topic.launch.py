#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    raw_topic = LaunchConfiguration('raw_topic', default='/esp32_scan')
    frame_id = LaunchConfiguration('frame_id', default='lidar_frame')
    version = LaunchConfiguration('version', default='4')
    baudrate = LaunchConfiguration('baudrate', default='230400')

    return LaunchDescription([
        DeclareLaunchArgument(
            'raw_topic',
            default_value=raw_topic,
            description='ESP32 raw UART bytes topic (std_msgs/UInt8MultiArray)'),
        DeclareLaunchArgument(
            'baudrate',
            default_value=baudrate,
            description='Original UART baudrate for byte timing'),
        DeclareLaunchArgument(
            'frame_id',
            default_value=frame_id,
            description='frame_id of lidar'),
        DeclareLaunchArgument(
            'version',
            default_value=version,
            description='lidar protocol version'),

        Node(
            package='sclidar_ros2',
            executable='sclidar_topic',
            name='sclidar_topic_scan_publisher',
            parameters=[{
                'raw_topic': raw_topic,
                'baudrate': baudrate,
                'version': version,
                'frame_id': frame_id,
            }],
            output='screen'),
    ])
