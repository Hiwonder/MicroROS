from ros_robot_controller_msgs.msg import MotorState, MotorsState

# 轮号：1=右后 · 2=左后 · 3=左前 · 4=右前
def _motors_msg(id_speed_pairs):
    msg = MotorsState()
    for sid, speed in id_speed_pairs:
        m = MotorState()
        m.id = int(sid)
        m.speed = float(speed)
        msg.data.append(m)
    return msg


class MecanumChassis:
    def __init__(self, wheelbase=0.1193, track_width=0.130, wheel_diameter=0.065):
        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_diameter = wheel_diameter

    def set_velocity(self, linear_x, linear_y, angular_z):
        r = (self.wheelbase + self.track_width) / 2.0
        v_fl = linear_x - linear_y - angular_z * r
        v_fr = linear_x + linear_y + angular_z * r
        v_rl = linear_x + linear_y - angular_z * r
        v_rr = linear_x - linear_y + angular_z * r
        return _motors_msg([
            (1, -v_rr),  # 右后
            (2, v_rl),  # 左后
            (3, -v_fl),  # 左前
            (4, v_fr),  # 右前
        ])
