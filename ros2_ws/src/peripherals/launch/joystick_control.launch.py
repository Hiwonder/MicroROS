from sdk.namespace import namespace_actions

from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    max_linear = LaunchConfiguration('max_linear').perform(context)
    max_angular = LaunchConfiguration('max_angular').perform(context)
    remap_cmd_vel = LaunchConfiguration('remap_cmd_vel').perform(context)

    # PS2: joy_node exposes /joy; control node reads /dev/input/js0 via pygame
    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{'dev': '/dev/input/js0', 'autorepeat_rate': 20.0}],
    )

    joystick_control_node = Node(
        package='peripherals',
        executable='joystick_control',
        name='joystick_control',
        output='screen',
        parameters=[{
            'max_linear': float(max_linear),
            'max_angular': float(max_angular),
        }],
        remappings=[('controller/cmd_vel', remap_cmd_vel)],
    )

    return [joy_node, joystick_control_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('max_linear', default_value='0.2'),
        DeclareLaunchArgument('max_angular', default_value='0.5'),
        DeclareLaunchArgument('remap_cmd_vel', default_value='controller/cmd_vel'),
        *namespace_actions(launch_setup),
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
