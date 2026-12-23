from sdk.namespace import namespace_actions, robot_frame, robot_namespace
import logging
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import GroupAction, TimerAction
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace, SetRemap


class _HideImuProcessStart(logging.Filter):
    def filter(self, record):
        if not record.getMessage().startswith('process started with pid'):
            return True
        name = record.name
        return 'apply_calib' not in name and 'complementary_filter' not in name


def launch_setup(context):
    screen = launch_config.get_screen_handler()
    if not any(isinstance(item, _HideImuProcessStart) for item in screen.filters):
        screen.addFilter(_HideImuProcessStart())

    compiled = os.environ.get('need_compile', 'False')

    imu_raw = LaunchConfiguration('imu_raw', default='imu_raw').perform(context)
    imu_out = LaunchConfiguration('imu_out', default='imu').perform(context)
    calib_file = LaunchConfiguration('calib_file', default='').perform(context).strip()
    calibrate_gyros = LaunchConfiguration('calibrate_gyros', default='true').perform(context)
    calibrate_gyros = calibrate_gyros.lower() in ('1', 'true', 'yes', 'on')
    ns = robot_namespace(context)

    if compiled == 'True':
        calibration_path = get_package_share_directory('calibration')
    else:
        calibration_path = '/home/ubuntu/ros2_ws/src/calibration'

    if not calib_file:
        calib_file = os.path.join(calibration_path, 'config/imu_calib.yaml')
    if not os.path.exists(calib_file):
        raise FileNotFoundError(f'Calibration file not found: {calib_file}')

    imu_calib_node = Node(
        package='imu_calib',
        executable='apply_calib_node',
        name='imu_calib',
        output='screen',
        parameters=[{
            'calib_file': calib_file,
            'calibrate_gyros': calibrate_gyros,
            'gyro_calib_samples': 200,
            'queue_size': 50,
            'frame_id': robot_frame(context, 'imu_link'),
        }],
        remappings=[
            ('raw', imu_raw),
            ('corrected', 'imu_corrected'),
        ],
    )

    imu_filter_node = Node(
        package='imu_complementary_filter',
        executable='complementary_filter_node',
        name='imu_filter',
        output='screen',
        parameters=[{
            'use_mag': False,

            'do_bias_estimation': not calibrate_gyros,
            'do_adaptive_gain': True,
            'publish_debug_topics': False,
            'gain_acc': 0.01,
            'publish_tf': False,
        }],
        remappings=[
            # 只用相对名，避免 /imu/... 绝对 remap 逃到根命名空间
            ('imu/data_raw', 'imu_corrected'),
            ('imu/data', imu_out),
        ],
    )

    # TimerAction 延后启动时不会继承外层 PushRosNamespace，这里再推一次
    return [
        TimerAction(
            period=2.0,
            actions=[
                GroupAction(actions=[
                    PushRosNamespace('/' + ns),
                    SetRemap(src='tf', dst='/tf'),
                    SetRemap(src='tf_static', dst='/tf_static'),
                    imu_calib_node,
                    imu_filter_node,
                ]),
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
