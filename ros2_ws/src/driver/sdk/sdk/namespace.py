import os
import re
import tempfile

import yaml

from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import PushRosNamespace, SetRemap

# 相对话题：有命名空间时写成 /ns/...；/map /tf 保持全局
_RVIZ_RELATIVE_TOPICS = frozenset({
    'robot_description',
    'scan',
    'plan',
    'local_plan',
    'global_costmap/costmap',
    'global_costmap/costmap_updates',
    'local_costmap/costmap',
    'local_costmap/costmap_updates',
    'waypoint_markers',
    'initialpose',
    'goal_pose',
    'clicked_point',
    'usb_cam/image_raw',
})
_RVIZ_KEEP_GLOBAL = frozenset({
    '/map', '/map_metadata', '/map_updates', '/tf', '/tf_static',
})
_RVIZ_TOPIC_ALIASES = {
    'image_raw': 'usb_cam/image_raw',
    '/image_raw': 'usb_cam/image_raw',
}


def normalize_name(value):
    """Strip whitespace and leading/trailing '/'; empty means root / unset."""
    value = str(value or '').strip().strip('/')
    return '' if value in ('', '/') else value


def robot_namespace(context):
    """Return the CLI namespace, or the exported ROS_NAMESPACE default."""
    value = normalize_name(
        LaunchConfiguration(
            'namespace', default=os.environ.get('ROS_NAMESPACE', '')
        ).perform(context)
    )
    if value and any(
        not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', part)
        for part in value.split('/')
    ):
        raise ValueError('namespace must contain valid ROS name components')
    return value


def robot_master(context=None):
    """Return MASTER (nav map owner), empty for single-robot / unset."""
    if context is not None:
        value = LaunchConfiguration(
            'master_name', default=os.environ.get('MASTER', '')
        ).perform(context)
    else:
        value = os.environ.get('MASTER', '')
    return normalize_name(value)


def map_owner(context):
    """Who publishes /map: map_owner:= → MASTER → this robot."""
    value = normalize_name(
        LaunchConfiguration('map_owner', default='').perform(context)
    )
    if value:
        return value
    master = robot_master(context)
    return master if master else robot_namespace(context)


def owns_map(context):
    """True when this robot should start map_server (not external)."""
    owner = map_owner(context)
    return owner == robot_namespace(context) and owner != 'external'


def require_map_owner(context):
    """SLAM may only run on the designated map owner; raise otherwise."""
    owner = map_owner(context)
    ns = robot_namespace(context)
    if owner != ns:
        raise RuntimeError(
            'Only the designated map_owner may launch SLAM; '
            f'set map_owner:=<namespace> or MASTER={ns} on this host '
            f'(map_owner={owner!r}, namespace={ns!r})'
        )
    return owner


def frame_prefix(context):
    """Return a slash-terminated robot prefix, empty for the root namespace."""
    ns = robot_namespace(context)
    return ns + '/' if ns else ''


def robot_frame(context, name):
    """Prefix robot frames once, leaving the shared fixed frame map global."""
    name = normalize_name(name)
    prefix = frame_prefix(context)
    if name == 'map' or not prefix or name.startswith(prefix):
        return name
    return prefix + name


def rewrite_rviz_config(
    rviz_config,
    namespace,
    *,
    prefix_fixed_frame=False,
    topic_aliases=None,
    extra_relative_topics=None,
):
    """Rewrite RobotModel TF Prefix / namespaced topics into a temp .rviz.

    namespace: already normalized (no leading/trailing '/').
    TF Prefix uses namespace without trailing '/' (RViz adds one).
    Description Topic durability forced to Transient Local.
    """
    namespace = normalize_name(namespace)
    ns_prefix = f'/{namespace}' if namespace else ''
    aliases = dict(_RVIZ_TOPIC_ALIASES)
    if topic_aliases:
        aliases.update(topic_aliases)
    relative = set(_RVIZ_RELATIVE_TOPICS)
    if extra_relative_topics:
        relative.update(extra_relative_topics)

    with open(rviz_config, encoding='utf-8') as stream:
        settings = yaml.safe_load(stream)

    def namespaced_topic(topic):
        topic = aliases.get(topic, topic)
        if topic in relative or topic in ('robot_description', '/robot_description'):
            bare = topic.lstrip('/')
            return f'{ns_prefix}/{bare}' if namespace else f'/{bare}'
        if topic.startswith('/') and topic not in _RVIZ_KEEP_GLOBAL:
            if namespace and not topic.startswith(ns_prefix + '/'):
                return ns_prefix + topic
            return topic
        return topic

    def rewrite(value):
        if isinstance(value, dict):
            for key, item in value.items():
                if key == 'TF Prefix' and isinstance(item, str):
                    value[key] = namespace
                elif key == 'Fixed Frame' and prefix_fixed_frame and isinstance(item, str):
                    if item and namespace and not item.startswith(namespace + '/'):
                        if item not in ('map',) and not item.startswith('/'):
                            value[key] = f'{namespace}/{item}'
                elif key == 'Description Topic' and isinstance(item, dict):
                    item['Durability Policy'] = 'Transient Local'
                    rewrite(item)
                elif key in ('Value', 'Topic') and isinstance(item, str):
                    if (item in relative or item in aliases
                            or item in ('robot_description', '/robot_description')
                            or (item.startswith('/') and item not in _RVIZ_KEEP_GLOBAL)):
                        value[key] = namespaced_topic(item)
                    else:
                        rewrite(item)
                else:
                    rewrite(item)
        elif isinstance(value, list):
            for item in value:
                rewrite(item)

    rewrite(settings)
    with tempfile.NamedTemporaryFile(mode='w', suffix='.rviz', delete=False) as stream:
        yaml.safe_dump(settings, stream)
        return stream.name


def namespace_actions(setup):
    """Scope standalone launches; included launches reuse the selected namespace.

    Always establish an explicit absolute namespace, including '/' for a root
    launch. Matching nested includes skip the push, preventing robot1/robot1.
    TF uses the shared global buses; frame IDs carry robot identity instead.
    """
    def scoped(context):
        ns = robot_namespace(context)
        current = normalize_name(
            context.launch_configurations.get('ros_namespace', '')
        )
        actions = []
        if 'ros_namespace' not in context.launch_configurations or current != ns:
            actions.append(PushRosNamespace('/' + ns))
        actions.extend([
            SetRemap(src='tf', dst='/tf'),
            SetRemap(src='tf_static', dst='/tf_static'),
            OpaqueFunction(function=setup),
        ])
        return [GroupAction(actions=actions)]

    return [
        DeclareLaunchArgument(
            'namespace',
            default_value=normalize_name(os.environ.get('ROS_NAMESPACE', '')),
        ),
        OpaqueFunction(function=scoped),
    ]
