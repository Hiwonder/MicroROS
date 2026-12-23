from sdk.namespace import namespace_actions, robot_frame
#!/usr/bin/env python3

from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    raw_topic = LaunchConfiguration('raw_topic', default='esp32_scan')
    lidar_frame_id = LaunchConfiguration('lidar_frame_id', default=robot_frame(context, 'lidar_frame'))
    version = LaunchConfiguration('version', default='4')
    baudrate = LaunchConfiguration('baudrate', default='230400')
    scan_raw = LaunchConfiguration('scan_raw', default='scan_raw')
    require_chunk_meta = LaunchConfiguration('require_chunk_meta', default='true')
    log_chunk_gaps = LaunchConfiguration('log_chunk_gaps', default='false')
    raw_qos_depth = LaunchConfiguration('raw_qos_depth', default='50')
    min_scan_points = LaunchConfiguration('min_scan_points', default='380')
    max_scan_points = LaunchConfiguration('max_scan_points', default='500')

    def as_bool(value):
        return value.perform(context).lower() in ('1', 'true', 'yes', 'on')

    sclidar_node = Node(
        package='sclidar_ros2',
        executable='sclidar_topic',
        name='sclidar_scan_publisher',
        parameters=[{
            'raw_topic': raw_topic.perform(context),
            'baudrate': int(baudrate.perform(context)),
            'version': int(version.perform(context)),
            'frame_id': robot_frame(context, lidar_frame_id.perform(context)),
            'require_chunk_meta': as_bool(require_chunk_meta),
            'log_chunk_gaps': as_bool(log_chunk_gaps),
            'raw_qos_depth': int(raw_qos_depth.perform(context)),
            'min_scan_points': int(min_scan_points.perform(context)),
            'max_scan_points': int(max_scan_points.perform(context)),
        }],
        output='screen',
        remappings=[('scan', scan_raw.perform(context))],
    )
    return [sclidar_node]


def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup),
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
