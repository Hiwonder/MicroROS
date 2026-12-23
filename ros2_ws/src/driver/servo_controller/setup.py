import os
from glob import glob
from setuptools import setup

package_name = 'servo_controller'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='MicroROS gimbal/arm servo_controller',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'servo_controller = servo_controller.servo_controller:main',
        ],
    },
)
