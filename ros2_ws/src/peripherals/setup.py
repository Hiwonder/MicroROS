from setuptools import setup

package_name = 'peripherals'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    # launch/config 由 CMakeLists install(DIRECTORY ...) 安装
    data_files=[],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='MicroROS peripherals: lidar/IMU view, teleop',
    license='Apache-2.0',
    # 可执行入口由 CMakeLists install(PROGRAMS ...) 安装
    entry_points={},
)
