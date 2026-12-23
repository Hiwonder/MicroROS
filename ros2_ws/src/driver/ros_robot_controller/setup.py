import os
from glob import glob
from setuptools import setup

package_name = 'ros_robot_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='MicroROS ros_robot_controller (gimbal PWM + arm bus)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ros_robot_controller = ros_robot_controller.ros_robot_controller_node:main',
        ],
    },
)
