from sdk.namespace import namespace_actions
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        servo_path = get_package_share_directory('servo_controller')
    else:
        servo_path = '/home/ubuntu/ros2_ws/src/driver/servo_controller'

    servo_node = Node(
        package='servo_controller',
        executable='servo_controller',
        name='servo_controller',
        output='screen',
        parameters=[os.path.join(servo_path, 'config/servo_controller.yaml')],
    )
    return [servo_node]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
