from sdk.namespace import namespace_actions
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

def launch_setup(context):
    node = Node(
        package='ros_robot_controller',
        executable='ros_robot_controller',
        name='ros_robot_controller',
        output='screen',
    )
    return [node]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
