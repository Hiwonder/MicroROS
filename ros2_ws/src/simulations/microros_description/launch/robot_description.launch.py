from sdk.namespace import (
    namespace_actions, frame_prefix as namespace_frame_prefix, robot_namespace,
    rewrite_rviz_config,
)
import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    frame_prefix = LaunchConfiguration('frame_prefix', default=namespace_frame_prefix(context))
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    use_gui = LaunchConfiguration('use_gui', default='true')

    if compiled == 'True':
        desc_path = get_package_share_directory('microros_description')
    else:
        desc_path = '/home/ubuntu/ros2_ws/src/simulations/microros_description'

    urdf_path = os.path.join(desc_path, 'urdf/microros.xacro')
    rviz_config = os.path.join(desc_path, 'rviz/view.rviz')
    meshes = 'file://' + os.path.join(desc_path, 'meshes')

    robot_description = subprocess.check_output(
        ['xacro', urdf_path, f'meshes:={meshes}'],
        text=True,
    )

    namespace = robot_namespace(context)
    prefix = frame_prefix.perform(context)
    use_gui_val = use_gui.perform(context).lower() in ('true', '1', 'yes')
    use_rviz_val = use_rviz.perform(context).lower() in ('true', '1', 'yes')

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'frame_prefix': prefix,
                'use_sim_time': use_sim_time,
            }],
        ),
    ]

    if use_gui_val:
        nodes.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ))
    else:
        nodes.append(Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
                'rate': 20.0,
            }],
        ))

    if use_rviz_val:
        rviz_config = rewrite_rviz_config(
            rviz_config, namespace, prefix_fixed_frame=True)
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
        ))

    return nodes


def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
