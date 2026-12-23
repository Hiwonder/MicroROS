import math
import threading
import time

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState

from ros_robot_controller_msgs.msg import (
    SetPWMServoState,
    PWMServoState,
    ServosPosition,
    ServoPosition,
)
from servo_controller_msgs.msg import ServosPosition as CtrlServosPosition
from servo_controller.joint_position_controller import JointPositionController

class ServoController(Node):

    def __init__(self):
        super().__init__('servo_controller', allow_undeclared_parameters=True, automatically_declare_parameters_from_overrides=True)

        self.controllers = {}
        self.positions = {}

        self.load_joints()

        self.pwm_pub = self.create_publisher(SetPWMServoState, 'ros_robot_controller/pwm_servo/set_state', 10)
        self.bus_pub = self.create_publisher(ServosPosition, 'ros_robot_controller/bus_servo/set_position', 10)
        self.joint_states_pub = self.create_publisher(JointState, '~/joint_states', 1)

        self.create_subscription(CtrlServosPosition, 'servo_controller', self.on_servo_command, 1)
        self.create_subscription(JointState, 'joint_controller', self.on_joint_command, 1)
        self.create_subscription(ServosPosition, 'arm_controller', self.on_arm_command, 1)

        self.create_service(Trigger, '~/init_finish', self.on_init_check)

        self.clock = self.get_clock()
        threading.Thread(target=self.publish_loop, daemon=True).start()

    def load_joints(self):
        joints_param = self.get_parameters_by_prefix('joints')
        joint_data = {}
        for k, v in joints_param.items():
            parts = k.split('.')
            if len(parts) < 2:
                continue
            name, attr = parts[0], parts[1]
            joint_data.setdefault(name, {})[attr] = v.value

        for name, cfg in joint_data.items():
            ctrl = JointPositionController(cfg, name)
            self.controllers[name] = ctrl
            self.positions[ctrl.servo_id] = ctrl.init_pulse

        try:
            self.arm_servo_ids = [
                int(x) for x in self.get_parameter('arm_servo_ids').value]
        except Exception:
            self.arm_servo_ids = [1, 2, 3, 4]

    def on_init_check(self, request, response):
        response.success = True
        response.message = 'ready'
        return response

    def publish_pwm(self, duration, positions):
        msg = SetPWMServoState()
        msg.duration = float(duration)
        for sid, pulse in positions:
            s = PWMServoState()
            s.id = [int(sid)]
            s.position = [int(pulse)]
            msg.state.append(s)
        self.pwm_pub.publish(msg)

    def publish_bus(self, duration, positions):
        msg = ServosPosition()
        msg.duration = float(duration)
        for sid, pos in positions:
            sp = ServoPosition()
            sp.id = int(sid)
            sp.position = int(pos)
            msg.position.append(sp)
        self.bus_pub.publish(msg)

    def on_servo_command(self, msg):
        positions = []
        for i in msg.position:
            sid = int(i.id)
            val = float(i.position)
            ctrl = None
            for c in self.controllers.values():
                if c.servo_id == sid:
                    ctrl = c
                    break
            if ctrl is None:
                continue

            if msg.position_unit == 'rad':
                pulse = ctrl.rad_to_pulse(val)
            elif msg.position_unit == 'deg':
                pulse = ctrl.rad_to_pulse(math.radians(val))
            else:
                pulse = int(max(ctrl.min_pulse, min(ctrl.max_pulse, val)))

            self.positions[sid] = pulse
            positions.append([sid, pulse])

        if positions:
            self.publish_pwm(msg.duration, positions)

    def on_joint_command(self, msg):
        for name, rad in zip(msg.name, msg.position):
            if name not in self.controllers:
                continue
            ctrl = self.controllers[name]
            pulse = ctrl.rad_to_pulse(rad)
            self.positions[ctrl.servo_id] = pulse
            self.publish_pwm(0.02, [[ctrl.servo_id, pulse]])
            time.sleep(0.005)

    def on_arm_command(self, msg):
        data = []
        for p in msg.position:
            sid = int(p.id)
            if self.arm_servo_ids and sid not in self.arm_servo_ids:
                continue
            pos = int(max(0, min(1000, p.position)))
            data.append([sid, pos])
        if data:
            self.publish_bus(msg.duration, data)

    def publish_loop(self):
        while rclpy.ok():
            try:
                msg = JointState()
                msg.header.stamp = self.clock.now().to_msg()
                for name, ctrl in self.controllers.items():
                    msg.name.append(name)
                    pulse = self.positions.get(ctrl.servo_id, ctrl.init_pulse)
                    msg.position.append(ctrl.pulse_to_rad(pulse))
                if msg.name:
                    self.joint_states_pub.publish(msg)
            except Exception:
                pass
            time.sleep(0.02)

def main():
    rclpy.init()
    node = ServoController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

if __name__ == '__main__':
    main()
