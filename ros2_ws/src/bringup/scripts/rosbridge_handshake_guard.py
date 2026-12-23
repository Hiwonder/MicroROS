#!/usr/bin/env python3
"""Patch rosbridge WebSocket upgrade: require ROS_DOMAIN_ID and PORT from .typerc."""

import runpy

TYPERC = "/home/ubuntu/ros2_ws/.typerc"
ROSBRIDGE = "/opt/ros/humble/lib/rosbridge_server/rosbridge_websocket.py"


def load_expected():
    domain = port = ""
    with open(TYPERC, encoding="utf-8") as handle:
        for line in handle:
            line = line.split("#", 1)[0].strip()
            if line.startswith("export ROS_DOMAIN_ID="):
                domain = line.split("=", 1)[1].strip().strip("\"'")
            elif line.startswith("export MICROROS_AP_PORT="):
                port = line.split("=", 1)[1].strip().strip("\"'")
    return domain, port


EXPECTED_DOMAIN, EXPECTED_PORT = load_expected()

import rosbridge_server.websocket_handler as handler

_orig_get = handler.RosbridgeWebSocket.get


async def _guarded_get(self, *args, **kwargs):
    domain = self.get_query_argument("ROS_DOMAIN_ID", default="").strip()
    port = self.get_query_argument("PORT", default="").strip()
    if domain != EXPECTED_DOMAIN or port != EXPECTED_PORT:
        node = handler.RosbridgeWebSocket.node_handle
        if node is not None:
            node.get_logger().error(
                f"Handshake rejected: ROS_DOMAIN_ID={domain or '-'} PORT={port or '-'} "
                f"(expect {EXPECTED_DOMAIN} / {EXPECTED_PORT})"
            )
        self.set_status(403)
        self.finish("ROS_DOMAIN_ID or PORT mismatch")
        return
    await _orig_get(self, *args, **kwargs)


handler.RosbridgeWebSocket.get = _guarded_get
runpy.run_path(ROSBRIDGE, run_name="__main__")
