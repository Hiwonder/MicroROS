from sdk.namespace import namespace_actions
from launch_ros.actions import Node
from launch import LaunchDescription, LaunchService
from launch.actions import OpaqueFunction 

def launch_setup(context):
    tts_node = Node(
        package='large_models',
        executable='tts_node',
        output='screen',
    )

    return [
            tts_node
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
