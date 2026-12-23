import math

class JointPositionController:
    def __init__(self, joint_config, joint_name):
        self.joint_name = joint_name
        self.servo_id = int(joint_config['id'])
        self.init_pulse = int(joint_config['init'])
        self.min_pulse = int(joint_config['min'])
        self.max_pulse = int(joint_config['max'])
        self.angle_range_deg = float(joint_config.get('angle_range', 180))

        self.pulse_range = self.max_pulse - self.min_pulse
        self.angle_range_rad = math.radians(self.angle_range_deg)
        self.half_angle_rad = self.angle_range_rad / 2.0
        self.pulses_per_radian = self.pulse_range / self.angle_range_rad
        self.radians_per_pulse = self.angle_range_rad / self.pulse_range

    def rad_to_pulse(self, rad):
        rad = max(-self.half_angle_rad, min(self.half_angle_rad, rad))
        pulse = self.init_pulse + rad * self.pulses_per_radian
        return int(max(self.min_pulse, min(self.max_pulse, pulse)))

    def pulse_to_rad(self, pulse):
        return (pulse - self.init_pulse) * self.radians_per_pulse
