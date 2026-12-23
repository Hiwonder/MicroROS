from sdk.namespace import namespace_actions, robot_frame
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    raw_topic = LaunchConfiguration('raw_topic', default='esp32_scan').perform(context)
    frame_id = robot_frame(context, LaunchConfiguration('lidar_frame_id', default='lidar_frame').perform(context))
    version = LaunchConfiguration('version', default='4').perform(context)
    baudrate = LaunchConfiguration('baudrate', default='230400').perform(context)
    scan_raw = LaunchConfiguration('scan_raw', default='scan_raw').perform(context)
    scan_topic = LaunchConfiguration('scan_topic', default='scan').perform(context)
    require_chunk_meta = LaunchConfiguration('require_chunk_meta', default='true').perform(context)
    log_chunk_gaps = LaunchConfiguration('log_chunk_gaps', default='false').perform(context)
    raw_qos_depth = LaunchConfiguration('raw_qos_depth', default='50').perform(context)
    # Higher min drops incomplete revolutions that cause stuttery /scan frames.
    min_scan_points = LaunchConfiguration('min_scan_points', default='380').perform(context)
    max_scan_points = LaunchConfiguration('max_scan_points', default='560').perform(context)
    use_filter = _as_bool(LaunchConfiguration('use_filter', default='false').perform(context))

    if compiled == 'True':
        peripherals_path = get_package_share_directory('peripherals')
    else:
        peripherals_path = '/home/ubuntu/ros2_ws/src/peripherals'

    scan_out = scan_raw if use_filter else scan_topic

    actions = [
        Node(
            package='sclidar_ros2',
            executable='sclidar_topic',
            name='sclidar_scan_publisher',
            parameters=[{
                'raw_topic': raw_topic,
                'baudrate': int(baudrate),
                'version': int(version),
                'frame_id': frame_id,
                'require_chunk_meta': _as_bool(require_chunk_meta),
                'log_chunk_gaps': _as_bool(log_chunk_gaps),
                'raw_qos_depth': int(raw_qos_depth),
                'min_scan_points': int(min_scan_points),
                'max_scan_points': int(max_scan_points),
            }],
            output='screen',
            remappings=[('scan', scan_out)],
        ),
    ]
    if use_filter:
        actions.append(Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_to_scan_filter_chain',
            output='screen',
            parameters=[os.path.join(peripherals_path, 'config/lidar_filters.yaml')],
            remappings=[
                ('scan', scan_raw),
                ('scan_filtered', scan_topic),
            ],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
