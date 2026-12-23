from sdk.namespace import (
    namespace_actions, frame_prefix, robot_namespace, robot_master, rewrite_rviz_config,
)
import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import OpaqueFunction, IncludeLaunchDescription, ExecuteProcess,DeclareLaunchArgument,TimerAction,GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context):
    compiled = os.environ.get('need_compile', 'False')

    use_yolo_detect = LaunchConfiguration('use_yolo_detect',default='false')

    map_name = LaunchConfiguration('map', default='map_01')
    robot_name = robot_namespace(context)
    prefix = frame_prefix(context)
    master_name = robot_master(context)

    file_name = LaunchConfiguration('file_name', default='road_network')
    file_name_arg = DeclareLaunchArgument('file_name', default_value=file_name)
    use_rviz = LaunchConfiguration('use_rviz', default='true')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='true')

    if compiled == 'True':
        road_network_example_package_path = get_package_share_directory(
            'road_network'
        )
        controller_package_path = get_package_share_directory('controller')
        peripherals_package_path = get_package_share_directory('peripherals')
    else:
        road_network_example_package_path = '/home/ubuntu/ros2_ws/src/road_network'
        controller_package_path = '/home/ubuntu/ros2_ws/src/driver/controller'
        peripherals_package_path = '/home/ubuntu/ros2_ws/src/peripherals'

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                road_network_example_package_path,
                'launch/include/navigation.launch.py'
            )
        ),
        launch_arguments={
            'sim': 'false',
            'map': map_name,
            'robot_name': robot_name,
            'master_name': master_name,
            'use_rpp': 'true',
            'use_teb': 'false',
        }.items(),
    )

    rviz_name = 'navigation_road_network.rviz'
    rviz_config = os.path.join(road_network_example_package_path, 'config', rviz_name)
    if use_rviz.perform(context).lower() in ('true', '1', 'yes'):
        rviz_config = rewrite_rviz_config(rviz_config, robot_name)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_road_network',
        arguments=['-d', rviz_config],
        output='screen',
        remappings=[('tf', '/tf'), ('tf_static', '/tf_static')],
        condition=IfCondition(use_rviz),
    )

    navigation_controller_node = Node(
        package='road_network',
        executable='nav2_execution_node',
        name='nav2_execution_node',
        output='screen'
    )

    road_network_navigator_node = Node(
        package='road_network',
        executable='road_network_navigator',
        name='road_network_navigator',
        output='screen',
        parameters=[{
            'file_name':file_name,
            'use_yolo_detect': use_yolo_detect,
        }]
    )

    camera_topic = LaunchConfiguration('camera_topic')
    model_name = LaunchConfiguration('model_name')
    model_size = ParameterValue(LaunchConfiguration('model_size'), value_type=int)
    conf = ParameterValue(LaunchConfiguration('conf'), value_type=float)
    yolo_display = ParameterValue(LaunchConfiguration('yolo_display'), value_type=bool)

    camera_topic_arg = DeclareLaunchArgument('camera_topic', default_value='usb_cam/image_raw')

    compressed_to_raw_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(peripherals_package_path, 'launch/compressed_to_raw.launch.py')),
        condition=IfCondition(use_yolo_detect),
    )
    model_name_arg = DeclareLaunchArgument('model_name', default_value='best_traffic_26')
    model_size_arg = DeclareLaunchArgument('model_size', default_value='0')
    conf_arg = DeclareLaunchArgument('conf', default_value='0.5')
    yolo_display_arg = DeclareLaunchArgument('yolo_display', default_value='false')

    yolo_node = Node(
        package='example',
        executable='yolo_node',
        name='yolo',
        output='screen',
        parameters=[{
            'start': False,
            'image_topic': camera_topic,
            'model': model_name,
            'model_size': model_size,
            'conf': conf,
            'task': 'detect',
            'display': yolo_display,
        }]
    )

    navigation_start_launch = GroupAction(
     actions=[

         rviz_node,
         TimerAction(
             period=3.0,
             actions=[navigation_launch],
         ),
      ]
    )

    return [
        file_name_arg,
        use_rviz_arg,

        camera_topic_arg,
        model_name_arg,
        model_size_arg,
        conf_arg,
        yolo_display_arg,

        navigation_start_launch,
        compressed_to_raw_launch,
        GroupAction(actions=[yolo_node], condition=IfCondition(use_yolo_detect)),
        navigation_controller_node,
        road_network_navigator_node,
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
