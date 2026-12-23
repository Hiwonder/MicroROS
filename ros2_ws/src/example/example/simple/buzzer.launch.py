from sdk.namespace import namespace_actions
from launch import LaunchDescription, LaunchService
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):
    buzzer_node = Node(
        package='example',
        executable='buzzer_node',
        output='screen',
        parameters=[{
            'enable': ParameterValue(LaunchConfiguration('enable'), value_type=bool),
            'freq': ParameterValue(LaunchConfiguration('freq'), value_type=int),
            'on_time': ParameterValue(LaunchConfiguration('on_time'), value_type=float),
            'off_time': ParameterValue(LaunchConfiguration('off_time'), value_type=float),
            'repeat': ParameterValue(LaunchConfiguration('repeat'), value_type=int),
            'once': ParameterValue(LaunchConfiguration('once'), value_type=bool),
        }],
    )
    return [buzzer_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enable', default_value='true'),
        DeclareLaunchArgument('freq', default_value='1900'),
        DeclareLaunchArgument('on_time', default_value='0.1'),
        DeclareLaunchArgument('off_time', default_value='0.2'),
        DeclareLaunchArgument('repeat', default_value='10'),
        DeclareLaunchArgument('once', default_value='true'),
        *namespace_actions(launch_setup),
    ])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
