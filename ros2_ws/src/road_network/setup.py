import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'road_network'

def files_only(pattern):
    return [path for path in glob(pattern) if os.path.isfile(path)]

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), files_only('launch/*.launch.py')),
        (os.path.join('share', package_name, 'launch', 'include'),
         files_only('launch/include/*')),
        (os.path.join('share', package_name, 'config'), files_only('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='Road network navigation and operator interface.',
    license='TODO: License declaration',
    entry_points={'console_scripts': [
        'road_network_navigator = road_network.road_network_navigator:main',
        'nav2_execution_node = road_network.nav2_execution_node:main',
        'road_network_ui = road_network.road_network_ui:main',
        'road_network_builder = road_network.road_network_builder:main',
    ]},
)
