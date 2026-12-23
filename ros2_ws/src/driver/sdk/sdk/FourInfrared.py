#!/usr/bin/python3
# coding=utf8

import time

class FourInfrared:
    def __init__(self, node=None, topic='line_sensors', address=0x78, bus=1,
                 on_update=None):
        self.address = address
        self._data = [False, False, False, False]
        self._mask = 0
        self._use_ros = node is not None
        self._bus = None
        self._last_msg_time = 0.0
        self._msg_count = 0
        self._on_update = on_update  # callable(mask, bits) | None

        if self._use_ros:
            from std_msgs.msg import Int32
            from rclpy.qos import QoSProfile, QoSReliabilityPolicy
            qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(Int32, topic, self._on_line_sensors, qos)
            return

        try:
            import smbus
        except ImportError:
            import smbus2 as smbus
        self._bus = smbus.SMBus(bus)

    def set_on_update(self, cb):
        self._on_update = cb

    def _on_line_sensors(self, msg):
        value = int(msg.data) & 0x0F
        self._mask = value
        self._data = [bool(value & (1 << n)) for n in range(4)]
        self._last_msg_time = time.monotonic()
        self._msg_count += 1
        if self._on_update is not None:
            self._on_update(self._mask, list(self._data))

    def has_fresh_data(self, timeout=0.3):
        if not self._use_ros:
            return True
        if self._msg_count <= 0:
            return False
        return (time.monotonic() - self._last_msg_time) <= timeout

    def readMask(self):
        if self._use_ros:
            return self._mask
        bits = self.readData()
        return sum((1 << i) for i, on in enumerate(bits) if on)

    def readData(self, register=0x01):
        if self._use_ros:
            return list(self._data)
        value = self._bus.read_byte_data(self.address, register) & 0x0F
        self._mask = value
        self._data = [True if value & v > 0 else False for v in [0x01, 0x02, 0x04, 0x08]]
        self._last_msg_time = time.monotonic()
        self._msg_count += 1
        return list(self._data)


if __name__ == '__main__':
    line = FourInfrared()
    while True:
        data = line.readData()
        print('Sensor1:', data[0], ' Sensor2:', data[1],
              ' Sensor3:', data[2], ' Sensor4:', data[3])
        time.sleep(0.1)
