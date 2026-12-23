#!/usr/bin/env python3
import os
import re
import sys
import socket
import importlib


def get_cpu_serial_number():
    # 板子：device-tree；虚拟机等环境回退 machine-id / hostname
    for path in (
            '/proc/device-tree/serial-number',
            '/sys/firmware/devicetree/base/serial-number',
    ):
        try:
            with open(path, 'rb') as f:
                raw = f.read().split(b'\x00')[0].decode('utf-8', 'ignore').strip()
            if raw:
                return raw[-9:] if len(raw) >= 9 else raw
        except OSError:
            pass
    try:
        with open('/etc/machine-id', 'r') as f:
            mid = f.read().strip()
        if mid:
            return mid[:8]
    except OSError:
        pass
    return socket.gethostname()[:8]


def update_globals(module):
    if module in sys.modules:
        mdl = importlib.reload(sys.modules[module])
    else:
        mdl = importlib.import_module(module)
    if "__all__" in mdl.__dict__:
        names = mdl.__dict__["__all__"]
    else:
        names = [x for x in mdl.__dict__ if not x.startswith("_")]
    globals().update({k: getattr(mdl, k) for k in names})


def _export_value(data: str, name: str, default: str = '') -> str:
    m = re.search(rf'^export\s+{re.escape(name)}=(.*)$', data, re.M)
    if not m:
        return default
    return m.group(1).strip().strip("'\"")


def get_typerc(path='/home/ubuntu/ros2_ws/.typerc'):
    with open(path, 'r') as f:
        data = f.read()

    machine = _export_value(data, 'MACHINE_TYPE', 'MicroROS')
    # 旧配置 CAMERA_TYPE；当前 .typerc 可能没有，默认 usb_cam
    depth_camera_type = _export_value(data, 'CAMERA_TYPE', 'usb_cam')
    chassis_type = _export_value(data, 'CHASSIS_TYPE', '')

    version_raw = _export_value(data, 'VERSION', '|V1.0.0|')
    # "|V1.0.0|2026-09-07|" -> "1.0"
    parts = version_raw.split('|')
    ver = parts[1] if len(parts) > 1 else version_raw
    app_version = ver[1:4] if ver.startswith('V') or ver.startswith('v') else ver[:3]

    # 分辨率：优先 MICROROS_CAMERA_*，否则按相机类型
    try:
        img_w = int(_export_value(data, 'MICROROS_CAMERA_WIDTH', '0') or '0')
        img_h = int(_export_value(data, 'MICROROS_CAMERA_HEIGHT', '0') or '0')
    except ValueError:
        img_w, img_h = 0, 0

    return machine, app_version, depth_camera_type, chassis_type, img_w, img_h


if __name__ == "__main__":
    host = '0.0.0.0'
    port = 9027
    (machine_type, app_version, depth_camera_type,
     chassis_type, img_w, img_h) = get_typerc()

    if chassis_type == "Mecanum":
        robot_type = f"{machine_type}_{'MECANUM'}_ROS2_{app_version}"
    elif chassis_type == "Track":
        robot_type = f"{machine_type}_{'TRACK'}_ROS2_{app_version}"
    else:
        robot_type = f"{machine_type}_ROS2_{app_version}"

    print(robot_type)

    sn = get_cpu_serial_number().ljust(32, '0')
    WIFI_AP_SSID = ''.join(["WN-", sn[0:8]])
    WIFI_STA_SSID = ""

    if img_w > 0 and img_h > 0:
        IMG_W, IMG_H = img_w, img_h
    elif depth_camera_type == 'aurora':
        IMG_W, IMG_H = 640, 400
    else:
        IMG_W, IMG_H = 640, 480

    path = os.path.split(os.path.realpath(__file__))[0]
    config_file_name = "wifi_conf.py"
    external_config_file_dir_path = path
    external_config_file_path = os.path.join(external_config_file_dir_path, config_file_name)
    if os.path.exists(external_config_file_path):
        sys.path.insert(0, external_config_file_dir_path)
        update_globals(os.path.splitext(config_file_name)[0])

    sn = WIFI_AP_SSID[3:].ljust(32, '0')

    udpServer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udpServer.bind((host, port))
    print(f'UDP discover on {host}:{port}  identity={robot_type}_{IMG_W}_{IMG_H}:{sn[:8]}...')
    while True:
        data, addr = udpServer.recvfrom(1024)
        msg = str(data, encoding='utf-8')
        full_identity = f"{robot_type}_{IMG_W}_{IMG_H}:{sn}"
        print(full_identity, addr)
        if msg == "LOBOT_NET_DISCOVER":
            udpServer.sendto(bytes(full_identity + "\n", encoding='utf-8'), addr)
