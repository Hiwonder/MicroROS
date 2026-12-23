import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'smart_logistics'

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
         files_only('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='Smart logistics line-follow routes + color pick/place.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'smart_logistics = smart_logistics.smart_logistics:main',
            'logistics_color_pick = smart_logistics.color_pick:main',
        ],
    },
)
