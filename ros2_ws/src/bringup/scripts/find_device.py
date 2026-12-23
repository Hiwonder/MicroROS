#!/usr/bin/env python3

from __future__ import annotations

import os
import re
import socket
import subprocess
import sys

TYPERC = "/home/ubuntu/ros2_ws/.typerc"
IFACE = os.environ.get("APP_DISCOVER_IFACE", "ens33")
PORT = int(os.environ.get("APP_DISCOVER_PORT", "9027"))
DISCOVER_MSG = "LOBOT_NET_DISCOVER"

# App 协议固定：三轮差速 + usb_cam 640x480
MACHINE_TYPE = "MicroROS_Differential"
IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480


def _run(cmd: list[str]) -> str:
    return subprocess.check_output(cmd, text=True, stderr=subprocess.DEVNULL).strip()


def get_iface_ipv4(iface: str = IFACE) -> str:
    out = _run(["ip", "-4", "-o", "addr", "show", "dev", iface])
    for part in out.split():
        if "/" in part and part[0].isdigit():
            return part.split("/", 1)[0]
    raise RuntimeError(f"{iface} has no IPv4 address")


def get_iface_mac(iface: str = IFACE) -> str:
    path = f"/sys/class/net/{iface}/address"
    with open(path, "r", encoding="utf-8") as f:
        return f.read().strip().replace(":", "").upper()


def get_app_version(path: str = TYPERC) -> str:
    app_version = "1.0"
    if not os.path.exists(path):
        return app_version
    with open(path, "r", encoding="utf-8") as f:
        data = f.read()
    m = re.search(r"export\s+VERSION\s*=\s*(.*)", data)
    if not m:
        return app_version
    ver = m.group(1).strip().strip("\"'")
    parts = ver.split("|")
    if len(parts) > 1 and len(parts[1]) >= 4:
        # |V1.0.0|... → "1.0"
        app_version = parts[1][1:4]
    return app_version


def build_robot_type(app_version: str) -> str:
    return f"{MACHINE_TYPE}_ROS2_{app_version}"


def build_sn(mac_hex: str) -> str:
    stub = mac_hex[-8:] if len(mac_hex) >= 8 else mac_hex
    return stub.ljust(32, "0")


def main() -> int:
    try:
        ip = get_iface_ipv4(IFACE)
        mac = get_iface_mac(IFACE)
    except Exception as e:
        print(f"[find_device] ens33/iface error: {e}", file=sys.stderr)
        return 1

    app_version = get_app_version()
    robot_type = build_robot_type(app_version)
    sn = build_sn(mac)
    identity = f"{robot_type}_{IMAGE_WIDTH}_{IMAGE_HEIGHT}:{sn}"

    print(f"[find_device] iface={IFACE} ip={ip} mac={mac}")
    print(f"[find_device] identity={identity}")
    print(f"[find_device] listen udp://{ip}:{PORT}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((ip, PORT))

    while True:
        data, addr = sock.recvfrom(1024)
        try:
            msg = data.decode("utf-8", errors="ignore").strip()
        except Exception:
            continue
        print(f"[find_device] from {addr}: {msg!r}")
        if msg == DISCOVER_MSG:
            sock.sendto((identity + "\n").encode("utf-8"), addr)
            print(f"[find_device] reply -> {addr}: {identity}")


if __name__ == "__main__":
    raise SystemExit(main())
