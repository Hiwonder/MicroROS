"""Construct original launch trees without starting any ROS or hardware processes."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[2]


def load_launch(path):
    spec = importlib.util.spec_from_file_location('namespace_test_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def construct(path, namespace=None, **arguments):
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    if namespace is not None:
        context.launch_configurations['namespace'] = namespace
    nodes, processes = [], []

    def visit(entity):
        condition = getattr(entity, 'condition', None)
        if condition and not condition.evaluate(context):
            return
        if isinstance(entity, Node):
            entity._perform_substitutions(context)
            parameters = {}
            for value, is_file in entity._Node__expanded_parameter_arguments or []:
                if is_file:
                    for config in (yaml.safe_load(Path(value).read_text()) or {}).values():
                        parameters.update(config.get('ros__parameters', {}))
            nodes.append((entity.node_package, entity.node_executable,
                          entity.expanded_node_namespace, parameters,
                          entity.expanded_remapping_rules))
            return
        if isinstance(entity, ExecuteProcess):
            processes.append(entity)
            return
        if isinstance(entity, TimerAction):
            children = entity.actions
        elif isinstance(entity, LaunchDescription):
            children = entity.entities
        else:
            children = entity.execute(context) or []
        for child in children:
            visit(child)

    visit(load_launch(path))
    return nodes, processes


@pytest.mark.parametrize('namespace', ['', 'robot1', 'fleet/robot2'])
@pytest.mark.parametrize('servo', ['true', 'false'])
def test_original_bringup(namespace, servo):
    nodes, processes = construct(ROOT / 'bringup/launch/bringup.launch.py', namespace,
                                 enable_servo_controller=servo)
    prefix = namespace + '/' if namespace else ''
    expected_namespace = '/' + namespace
    assert nodes
    assert all(ns == expected_namespace for _, _, ns, _, _ in nodes)
    assert sum(package == 'servo_controller' for package, *_ in nodes) == (servo == 'true')
    assert not any(package in ('multi_robot', 'micro_ros_agent') for package, *_ in nodes)
    by_executable = {executable: params for _, executable, _, params, _ in nodes}
    assert by_executable['odom_publisher']['base_frame_id'] == prefix + 'base_footprint'
    assert by_executable['odom_publisher']['odom_frame_id'] == prefix + 'odom'
    assert by_executable['ekf_node']['map_frame'] == 'map'
    assert by_executable['ekf_node']['world_frame'] == prefix + 'odom'
    assert by_executable['robot_state_publisher']['frame_prefix'] == prefix
    assert by_executable['apply_calib_node']['frame_id'] == prefix + 'imu_link'
    assert by_executable['compressed_to_raw']['frame_id'] == prefix + 'usb_cam'
    assert by_executable['sclidar_topic']['frame_id'] == prefix + 'lidar_frame'
    for _, _, _, _, remaps in nodes:
        assert ('tf', '/tf') in remaps
        assert ('tf_static', '/tf_static') in remaps
    assert len(processes) == 1  # rosbridge guard, never executed by this test


@pytest.mark.parametrize('namespace', ['', 'robot1'])
@pytest.mark.parametrize('relative', [
    'driver/controller/launch/controller.launch.py',
    'peripherals/launch/lidar_filter.launch.py',
    'peripherals/launch/imu_filter.launch.py',
    'peripherals/launch/compressed_to_raw.launch.py',
    'app/launch/start_app.launch.py',
])
def test_standalone_launch(relative, namespace):
    nodes, _ = construct(ROOT / relative, namespace)
    assert nodes
    assert all(ns == '/' + namespace for _, _, ns, _, _ in nodes)


def test_environment_default_and_cli_override(monkeypatch):
    from sdk.namespace import namespace_actions, robot_namespace
    monkeypatch.setenv('ROS_NAMESPACE', 'from_env')
    context = LaunchContext()
    actions = namespace_actions(lambda context: [])
    actions[0].execute(context)
    assert robot_namespace(context) == 'from_env'
    context.launch_configurations['namespace'] = ''
    assert robot_namespace(context) == ''
    context.launch_configurations['namespace'] = 'robot1'
    assert robot_namespace(context) == 'robot1'


@pytest.mark.parametrize('mode', ['AP', 'STA', 'UART'])
def test_optional_agent_preserves_transport(monkeypatch, mode):
    monkeypatch.setenv('MICROROS_MODE', mode)
    monkeypatch.setenv('MICROROS_AGENT_PORT', '9999')
    nodes, _ = construct(ROOT / 'bringup/launch/bringup.launch.py', 'robot1', start_agent='true')
    assert sum(package == 'micro_ros_agent' for package, *_ in nodes) == 1
    spec = importlib.util.spec_from_file_location(
        'agent_transport_test', ROOT / 'micro_ros/micro_ros_agent/launch/micro_ros_agent_launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    resolved_mode, args, _ = module.resolve_agent_transport()
    assert resolved_mode == mode
    assert args.startswith('serial --dev ') if mode == 'UART' else 'udp4 -p ' in args
    if mode == 'STA':
        assert '-p 9999' in args


@pytest.mark.parametrize('namespace', ['', 'from_env'])
def test_bringup_environment_default(monkeypatch, namespace):
    monkeypatch.setenv('ROS_NAMESPACE', namespace)
    nodes, _ = construct(ROOT / 'bringup/launch/bringup.launch.py')
    assert all(ns == '/' + namespace for _, _, ns, _, _ in nodes)


def test_reject_invalid_namespace():
    with pytest.raises(ValueError, match='valid ROS name'):
        construct(ROOT / 'bringup/launch/bringup.launch.py', 'bad-name')


@pytest.mark.parametrize('value, expected', [('', ''), (' /robot1/ ', 'robot1'), ('  ', '')])
def test_namespace_normalization(value, expected):
    from sdk.namespace import frame_prefix, robot_frame, robot_namespace
    context = LaunchContext()
    context.launch_configurations['namespace'] = value
    assert robot_namespace(context) == expected
    prefix = expected + '/' if expected else ''
    assert frame_prefix(context) == prefix
    assert robot_frame(context, 'base_footprint') == prefix + 'base_footprint'
    assert robot_frame(context, prefix + 'base_footprint') == prefix + 'base_footprint'
    assert robot_frame(context, '/map') == 'map'


@pytest.mark.parametrize('namespace', ['', 'robot1'])
@pytest.mark.parametrize('relative', [
    'driver/servo_controller/launch/servo_controller.launch.py',
    'driver/ros_robot_controller/launch/ros_robot_controller.launch.py',
    'micro_ros/micro_ros_agent/launch/micro_ros_agent_launch.py',
    'peripherals/launch/sclidar.launch.py',
    'peripherals/launch/joystick_control.launch.py',
    'peripherals/launch/teleop_key_control.launch.py',
    'peripherals/launch/imu_view.launch.py',
    'peripherals/launch/lidar_view.launch.py',
    'simulations/microros_description/launch/display.launch.py',
])
def test_other_standalone_launches(relative, namespace):
    nodes, _ = construct(ROOT / relative, namespace)
    assert nodes
    assert all(ns == '/' + namespace for _, _, ns, _, _ in nodes)


def test_cli_empty_overrides_environment(monkeypatch):
    monkeypatch.setenv('ROS_NAMESPACE', 'from_env')
    nodes, _ = construct(ROOT / 'bringup/launch/bringup.launch.py', '')
    assert all(ns == '/' for _, _, ns, _, _ in nodes)


def test_custom_robot_frames_are_prefixed_once():
    nodes, _ = construct(ROOT / 'driver/controller/launch/controller.launch.py', 'robot1',
                         base_frame='custom_base', odom_frame='robot1/custom_odom')
    params = {executable: params for _, executable, _, params, _ in nodes}
    assert params['odom_publisher']['base_frame_id'] == 'robot1/custom_base'
    assert params['odom_publisher']['odom_frame_id'] == 'robot1/custom_odom'
    assert params['ekf_node']['base_link_frame'] == 'robot1/custom_base'
