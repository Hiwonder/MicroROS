import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'factory_scene'


def files_only(pattern):
    return [path for path in glob(pattern) if os.path.isfile(path)]


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         files_only('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         files_only('config/*.yaml') + files_only('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='Factory road-network LLM logistics scene.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'llm_action_node = factory_scene.llm_action_node:main',
            'pick_place_node = factory_scene.pick_place_node:main',
        ],
    },
)
