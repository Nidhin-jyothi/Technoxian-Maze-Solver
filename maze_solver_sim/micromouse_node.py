#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math

from .utils import quaternion_to_yaw, normalize_angle, get_avg_range
from .mapping import Mapping, VISITED, WALL
from .motion_control import MotionController

class MicromouseNode(Node):
    def __init__(self):
        super().__init__('micromouse_node')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.mapping_loop)
        self.latest_scan = None
        self.latest_odom = None

        self.mapping = Mapping()
        self.motion = MotionController()

        self.state = "MOVE_FORWARD"
        self.target_yaw = None
        self.desired_yaw = None
        self.turn_angle = math.pi / 2
        self.wall_thresh_stop = 0.20
        self.last_turn_dir = "LEFT"

    def scan_callback(self, msg):
        self.latest_scan = msg

    def odom_callback(self, msg):
        self.latest_odom = msg

    def mapping_loop(self):
        if self.latest_scan is None or self.latest_odom is None:
            return
        x = self.latest_odom.pose.pose.position.x
        y = self.latest_odom.pose.pose.position.y
        current_yaw = quaternion_to_yaw(self.latest_odom.pose.pose.orientation)
        cell_x = min(max(int(x / 0.20 + self.mapping.map_size / 2), 0), self.mapping.map_size - 1)
        cell_y = min(max(int(y / 0.20 + self.mapping.map_size / 2), 0), self.mapping.map_size - 1)

        scan = self.latest_scan
        front = get_avg_range(scan, 0.0, 12.0)
        left = get_avg_range(scan, math.pi/2.0, 18.0)
        right = get_avg_range(scan, -math.pi/2.0, 18.0)

        self.mapping.update_map(cell_x, cell_y, front, left, right, current_yaw)
        twist = Twist()

        if self.state == "MOVE_FORWARD":
            if self.desired_yaw is None:
                self.desired_yaw = current_yaw
            if front < self.wall_thresh_stop:
                options = []
                if left > self.mapping.wall_thresh_go and self.mapping.look_ahead(cell_x, cell_y, current_yaw + math.pi/2) != VISITED:
                    options.append("LEFT")
                if right > self.mapping.wall_thresh_go and self.mapping.look_ahead(cell_x, cell_y, current_yaw - math.pi/2) != VISITED:
                    options.append("RIGHT")
                if not options:
                    if left > self.mapping.wall_thresh_go:
                        options.append("LEFT")
                    if right > self.mapping.wall_thresh_go:
                        options.append("RIGHT")
                if options:
                    dir_choice = options[0] if len(options) == 1 else (options[0] if self.last_turn_dir == "LEFT" else options[-1])
                    if dir_choice == "LEFT":
                        self.state = "TURN_LEFT"
                        self.target_yaw = normalize_angle(current_yaw + self.turn_angle)
                        self.last_turn_dir = "LEFT"
                    else:
                        self.state = "TURN_RIGHT"
                        self.target_yaw = normalize_angle(current_yaw - self.turn_angle)
                        self.last_turn_dir = "RIGHT"
                    self.desired_yaw = None
                else:
                    self.state = "TURN_BACK"
                    self.target_yaw = normalize_angle(current_yaw - self.turn_angle*2)
                    self.desired_yaw = None
            else:
                twist = self.motion.forward_control(left, right, self.desired_yaw, current_yaw)

        elif self.state in ["TURN_LEFT", "TURN_RIGHT", "TURN_BACK"]:
            twist, done = self.motion.turn_control(self.target_yaw, current_yaw)
            if done:
                twist.angular.z = 0.0
                self.state = "MOVE_FORWARD"
                self.desired_yaw = normalize_angle(self.target_yaw)

        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = MicromouseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
