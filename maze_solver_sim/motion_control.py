from geometry_msgs.msg import Twist
import math
from .utils import normalize_angle

class MotionController:
    def __init__(self):
        self.Kp_turn = 1.0
        self.max_turn_speed = 0.4
        self.min_turn_speed = 0.05
        self.forward_speed = 0.05
        self.Kc_center = 0.55
        self.max_center_turn = 0.30
        self.yaw_kp = 0.6

    def forward_control(self, left, right, desired_yaw, current_yaw):
        twist = Twist()
        center_error = left - right
        wall_term = max(-self.max_center_turn, min(self.Kc_center * center_error, self.max_center_turn))
        yaw_err = normalize_angle(desired_yaw - current_yaw)
        yaw_term = self.yaw_kp * yaw_err
        ang_cmd = max(-self.max_center_turn, min(wall_term + yaw_term, self.max_center_turn))
        twist.linear.x = self.forward_speed
        twist.angular.z = ang_cmd
        return twist

    def turn_control(self, target_yaw, current_yaw):
        twist = Twist()
        twist.linear.x = 0.0
        error = normalize_angle(target_yaw - current_yaw)
        turn_speed = self.Kp_turn * error
        if abs(turn_speed) < self.min_turn_speed and abs(error) > 0.02:
            turn_speed = self.min_turn_speed * (1 if turn_speed >= 0 else -1)
        turn_speed = max(-self.max_turn_speed, min(turn_speed, self.max_turn_speed))
        twist.angular.z = turn_speed
        done = abs(error) < 0.05
        return twist, done
