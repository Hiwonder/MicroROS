from sdk.namespace import namespace_actions
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchService
from launch.actions import IncludeLaunchDescription, OpaqueFunction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource

def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')
    if compiled == 'True':
        large_models_path = get_package_share_directory('large_models')
    else:
        large_models_path = '/home/ubuntu/ros2_ws/src/large_models/large_models'

    agent_process_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/agent_process.launch.py')),
    )

    tts_node_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(large_models_path, 'launch/tts_node.launch.py'))
    )

    return [
        LogInfo(msg=[
            'No mic/wakeup; chat via llm_chat_gui.py → /vocal_detect/asr_result']),
        agent_process_launch,
        tts_node_launch,
    ]

def generate_launch_description():
    return LaunchDescription([
        *namespace_actions(launch_setup)
    ])

if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
