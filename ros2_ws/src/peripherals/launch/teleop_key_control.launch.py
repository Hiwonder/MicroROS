from sdk.namespace import namespace_actions
import os

from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def launch_setup(context):
    prefix = LaunchConfiguration('prefix', default='').perform(context).strip()
    env = {
        'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '0'),
        'DISPLAY': os.environ.get('DISPLAY', ':0'),
    }
    xauth = os.environ.get('XAUTHORITY', '')
    if xauth:
        env['XAUTHORITY'] = xauth
    kwargs = dict(
        package='peripherals',
        executable='teleop_key_control',
        name='teleop_key_control',
        # Log to file only — avoid [teleop_key_control-1] spam on the console.
        output='log',
        additional_env=env,
    )
    if prefix:
        kwargs['prefix'] = prefix
        kwargs['emulate_tty'] = True
    return [Node(**kwargs)]

def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
