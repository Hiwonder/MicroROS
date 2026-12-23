from ros_robot_controller_msgs.msg import MotorState, MotorsState

# 差速驱动轮：1=右轮 · 2=左轮
def _motors_msg(id_speed_pairs):
    msg = MotorsState()
    for sid, speed in id_speed_pairs:
        m = MotorState()
        m.id = int(sid)
        m.speed = float(speed)
        msg.data.append(m)
    return msg


class DifferentialChassis:
    # Defaults match microros_description differential URDF (track≈0.122, wheel Ø≈0.066)
    # Pure spin at |ω|~0.4 → wheel ≈0.025, below friction; boost only for clear spins.
    MIN_SPIN_WHEEL_SPEED = 0.02

    def __init__(self, track_width=0.121926, wheel_diameter=0.06635, wheelbase=0.119):
        self.track_width = track_width
        self.wheel_diameter = wheel_diameter
        self.wheelbase = wheelbase

    def set_velocity(self, linear_x, linear_y, angular_z):
        half_l = self.track_width / 2.0
        v_l = linear_x - angular_z * half_l
        v_r = linear_x + angular_z * half_l

        # Boost only near-pure spins with meaningful ω. Skip tiny align ω (<0.25)
        # so fine pick corrections are not scaled into overshoot.
        if abs(linear_x) < 0.02 and abs(angular_z) >= 0.05:
            peak = max(abs(v_l), abs(v_r), 1e-6)
            if peak < self.MIN_SPIN_WHEEL_SPEED:
                scale = self.MIN_SPIN_WHEEL_SPEED / peak
                v_l *= scale
                v_r *= scale

        return _motors_msg([
            (1, -v_r),  # 右轮
            (2, v_l),   # 左轮
        ])
