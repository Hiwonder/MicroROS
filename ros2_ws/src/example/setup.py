import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'example'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('example', '**/*.launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'resource'), glob(os.path.join('resource', '*.dae'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'color_detect = example.color_detect.color_detect_node:main',
            'color_track = example.color_track.color_track_node:main',
            'hand_trajectory = example.hand_trajectory.hand_trajectory_node:main',
            'hand_track = example.hand_track.hand_track_node:main',
            'hand_detect = example.hand_track.hand_detect_node:main',
            'body_and_rgb_control = example.body_control.include.body_and_rgb_control:main',
            'body_control = example.body_control.include.body_control:main',
            'body_track = example.body_control.include.body_track:main',
            'fall_down_detect = example.body_control.include.fall_down_detect:main',
            'self_driving = example.self_driving.self_driving:main',

            'yolo_detect_demo = example.yolo_detect.yolo_detect_demo:main',
            'yolo_node = example.yolo_detect.yolo_node:main',

            'self_driving_automatic_pick = example.self_driving.self_driving_automatic_pick:main',

            'arm_hand_control = example.arm_control.arm_hand_control:main',
            'line_follow = example.line_follow.line_follow:main',
            'infrared_sensor_viewer = example.line_follow.infrared_sensor_viewer:main',
            'color_track_pick = example.color_track_pick.color_track_pick:main',
            'face_track = example.face_track.face_track_node:main',
            'automatic_pick = example.navigation_transport.automatic_pick:main',
            'navigation_transport = example.navigation_transport.navigation_transport:main',
            'buzzer_node = example.simple.buzzer_node:main',
        ],
    },
)
