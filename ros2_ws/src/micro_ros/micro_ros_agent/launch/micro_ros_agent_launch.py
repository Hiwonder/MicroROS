from sdk.namespace import namespace_actions
import os

from launch import LaunchDescription, LaunchService
from launch.actions import LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _env(name, default=''):
    value = os.environ.get(name)
    if value is None or value == '':
        return default
    return value


def resolve_agent_transport(port_override='', verbosity='4'):
    mode = _env('MICROROS_MODE', 'AP').upper()
    if mode not in ('AP', 'STA', 'UART'):
        mode = 'AP'

    if mode == 'UART':
        # 串口 micro-ROS：本机 Agent 开 serial，ESP32 走 UART/CDC
        baud = _env('MICROROS_UART_BAUDRATE', '115200')
        dev = _env('MICROROS_UART_DEV', '/dev/ttyACM0')
        args = 'serial --dev %s -b %s -v %s' % (dev, baud, verbosity)
        summary = 'UART 串口 | %s @ %s' % (dev, baud)
        return mode, args, summary

    if mode == 'STA':
        # 局域网：Agent 在本机 LAN IP 上监听 MICROROS_AGENT_PORT；
        # ESP32 用 set_config 的 agent_ip（上位机 IP）连过来
        port = port_override or _env('MICROROS_AGENT_PORT', '8888')
        args = 'udp4 -p %s -v %s' % (port, verbosity)
        summary = 'STA 局域网 | udp4 port %s（Agent=本机 LAN IP）' % port
        return mode, args, summary

    port = port_override or _env('MICROROS_AP_PORT', _env('MICROROS_AGENT_PORT', '8888'))
    agent_ip = _env('MICROROS_AP_AGENT_IP', '192.168.149.2')
    softap_ip = _env('MICROROS_AP_IP', '192.168.149.1')
    args = 'udp4 -p %s -v %s' % (port, verbosity)
    summary = 'AP 直连 | udp4 port %s（监听 %s，SoftAP 网关 %s）' % (port, agent_ip, softap_ip)
    return mode, args, summary


def agent_arguments(port_override='', verbosity='4'):
    _, args, _ = resolve_agent_transport(port_override, verbosity)
    return args


def launch_setup(context):
    port_override = LaunchConfiguration('agent_port', default='').perform(context)
    verbosity = LaunchConfiguration('verbosity', default='4').perform(context)
    domain = _env('ROS_DOMAIN_ID', '0')
    mode, args, summary = resolve_agent_transport(port_override, verbosity)

    agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=args.split(),
        additional_env={
            'ROS_DOMAIN_ID': domain,
            # The Agent binary and graph manager are linked to Fast DDS.
            'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
            'XRCE_DOMAIN_ID_OVERRIDE': _env('XRCE_DOMAIN_ID_OVERRIDE', domain),
            'MICROROS_MODE': mode,
        },
    )

    return [
        LogInfo(msg=['[micro_ros_agent] mode=', mode, ' | ', summary]),
        LogInfo(msg=['[micro_ros_agent] args=', args]),
        agent_node,
    ]


def generate_launch_description():
    return LaunchDescription([*namespace_actions(launch_setup)])


if __name__ == '__main__':
    ld = generate_launch_description()
    ls = LaunchService()
    ls.include_launch_description(ld)
    ls.run()
