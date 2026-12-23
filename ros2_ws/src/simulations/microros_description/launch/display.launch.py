from sdk.namespace import namespace_actions, frame_prefix as namespace_frame_prefix
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        desc_path = get_package_share_directory('microros_description')
    else:
        desc_path = '/home/ubuntu/ros2_ws/src/simulations/microros_description'

    use_sim_time = LaunchConfiguration('use_sim_time', default='false').perform(context)

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(desc_path, 'launch/robot_description.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'frame_prefix': namespace_frame_prefix(context),
                'use_rviz': 'true',
                'use_gui': 'true',
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
