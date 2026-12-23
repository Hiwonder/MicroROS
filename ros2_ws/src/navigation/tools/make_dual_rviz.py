#!/usr/bin/env python3
"""把单车 RViz 配置合并成多车配置（单 VM 同时带多台车时用）。

用法: make_dual_rviz.py <源 .rviz> <输出 .rviz> <ns1> <ns2> [...]
- Grid 和 /map 只保留一份，Fixed Frame 用 map；
- 其余显示项按车各复制一份，放进以车名命名的分组；
- "2D Pose Estimate / 2D Goal Pose / Publish Point" 每台车各一个，
  工具栏里按参数顺序排列（第一组是 ns1，第二组是 ns2）。
"""
import copy
import sys

import yaml

from sdk.namespace import normalize_name, rewrite_rviz_config

PER_ROBOT_TOOLS = (
    'rviz_default_plugins/SetInitialPose',
    'rviz_default_plugins/SetGoal',
    'rviz_default_plugins/PublishPoint',
)
# 每台车的激光点颜色，便于区分
SCAN_COLORS = ('255; 0; 0', '0; 170; 255', '0; 200; 0', '255; 170; 0')


def is_shared(display):
    if display.get('Class') == 'rviz_default_plugins/Grid':
        return True
    topic = display.get('Topic')
    topic = topic.get('Value') if isinstance(topic, dict) else topic
    return display.get('Class') == 'rviz_default_plugins/Map' and topic == '/map'


def main():
    if len(sys.argv) < 5:
        sys.exit(__doc__)
    src, dst = sys.argv[1], sys.argv[2]
    namespaces = [normalize_name(ns) for ns in sys.argv[3:]]

    configs = []
    for ns in namespaces:
        with open(rewrite_rviz_config(src, ns), encoding='utf-8') as stream:
            configs.append(yaml.safe_load(stream))

    merged = copy.deepcopy(configs[0])
    manager = merged['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = 'map'

    displays = [d for d in configs[0]['Visualization Manager']['Displays'] if is_shared(d)]
    for index, (ns, config) in enumerate(zip(namespaces, configs)):
        own = [d for d in config['Visualization Manager']['Displays'] if not is_shared(d)]
        for display in own:
            if display.get('Class') == 'rviz_default_plugins/LaserScan':
                display['Color Transformer'] = 'FlatColor'
                display['Color'] = SCAN_COLORS[index % len(SCAN_COLORS)]
        displays.append({
            'Class': 'rviz_common/Group',
            'Name': ns,
            'Enabled': True,
            'Displays': own,
        })
    manager['Displays'] = displays

    tools = [t for t in manager['Tools'] if t.get('Class') not in PER_ROBOT_TOOLS]
    for config in configs:
        tools.extend(t for t in config['Visualization Manager']['Tools']
                     if t.get('Class') in PER_ROBOT_TOOLS)
    manager['Tools'] = tools

    with open(dst, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(merged, stream)
    print(dst)


if __name__ == '__main__':
    main()
