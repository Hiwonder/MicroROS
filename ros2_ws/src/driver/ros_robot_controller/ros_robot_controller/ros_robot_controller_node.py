import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger

from ros_robot_controller_msgs.msg import (
    PWMServoState,
    SetPWMServoState,
    BuzzerState,
)
from ros_robot_controller_msgs.srv import GetPWMServoState

class SoftBoard:
    def __init__(self):
        self.pwm = {1: 1200, 2: 1500, 3: 1500, 4: 1500}
        self.pwm_offset = {1: 0, 2: 0, 3: 0, 4: 0}
        self.last_buzzer = None

    def pwm_servo_set_position(self, duration, positions):
        for sid, pos in positions:
            self.pwm[int(sid)] = int(pos)

    def pwm_servo_set_offset(self, servo_id, offset):
        self.pwm_offset[int(servo_id)] = int(offset)

    def pwm_servo_read_position(self, servo_id):
        return self.pwm.get(int(servo_id), 1500)

    def pwm_servo_read_offset(self, servo_id):
        return self.pwm_offset.get(int(servo_id), 0)

    def set_buzzer(self, freq, on_time, off_time, repeat=1):
        self.last_buzzer = (int(freq), float(on_time), float(off_time), int(repeat))

class RosRobotController(Node):

    def __init__(self, name='ros_robot_controller'):
        super().__init__(name)
        self.board = SoftBoard()

        self.create_subscription(SetPWMServoState, '~/pwm_servo/set_state', self.set_pwm_servo_state, 10)
        self.create_subscription(BuzzerState, '~/set_buzzer', self.set_buzzer_state, 5)

        self.create_service(GetPWMServoState, '~/pwm_servo/get_state', self.get_pwm_servo_state)
        self.create_service(Trigger, '~/init_finish', self.on_init_finish)

        self.board.pwm_servo_set_position(0.5, [[1, 1200], [2, 1500], [3, 1500], [4, 1500]])

    def on_init_finish(self, request, response):
        response.success = True
        response.message = 'ready'
        return response

    def set_buzzer_state(self, msg):
        if not msg.enable or not msg.data:
            self.board.last_buzzer = None
            return
        for item in msg.data:
            self.board.set_buzzer(item.freq, item.on_time, item.off_time, item.repeat)

    def set_pwm_servo_position(self, servo_id, position):
        self.board.pwm_servo_set_position(0.5, [[servo_id, position]])

    def set_pwm_servo_state(self, msg):
        data = []
        for s in msg.state:
            if s.offset:
                self.board.pwm_servo_set_offset(s.id[0], s.offset[0])
            if s.position:
                data.append([s.id[0], s.position[0]])
        if data:
            self.board.pwm_servo_set_position(msg.duration, data)

    def get_pwm_servo_state(self, request, response):
        states = []
        for cmd in request.cmd:
            st = PWMServoState()
            st.id = [cmd.id]
            if cmd.get_position:
                st.position = [int(self.board.pwm_servo_read_position(cmd.id))]
            if cmd.get_offset:
                st.offset = [int(self.board.pwm_servo_read_offset(cmd.id))]
            states.append(st)
        response.success = True
        response.state = states
        return response

def main():
    rclpy.init()
    node = RosRobotController('ros_robot_controller')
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
