import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'large_models_examples'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.*'))),
        (os.path.join('share', package_name, 'scripts'), glob(os.path.join('scripts', '*.*'))),
        (os.path.join('share', package_name, 'large_models_examples', 'function_calling'), glob(os.path.join('large_models_examples', 'function_calling', '*.*'))),
        (os.path.join('share', package_name, 'large_models_examples', 'large_model_app_control'), glob(os.path.join('large_models_examples', 'large_model_app_control', '*.*'))),
        (os.path.join('share', package_name, 'large_models_examples', 'function_calling','road_network_llm'), glob(os.path.join('large_models_examples', 'function_calling', 'road_network_llm','*.*'))),

    ],
    install_requires=['setuptools'],
    package_data={
        'large_models_examples': [
            'resources/models/*',
        ],
    },
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='1270161395@qq.com',
    description='Large model application examples.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'function_call = large_models_examples.function_call:main',
            'llm_chat = large_models_examples.llm_chat:main',
            'llm_control_move = large_models_examples.llm_control_move:main',
            'llm_visual_patrol = large_models_examples.llm_visual_patrol:main',
            'llm_weather = large_models_examples.llm_weather:main',
            'navigation_controller = large_models_examples.navigation_controller:main',
            'vllm_color_track = large_models_examples.vllm_color_track:main',
            'vllm_navigation = large_models_examples.vllm_navigation:main',
            'vllm_track = large_models_examples.vllm_track:main',
            'vllm_with_camera = large_models_examples.vllm_with_camera:main',
            'llm_control = large_models_examples.function_calling.llm_control:main',
            'lm_app = large_models_examples.large_model_app_control.large_model_app_control_node:main',

            'road_network_tool = large_models_examples.function_calling.road_network_llm.road_network_tool:main',

        ],
    },
)
