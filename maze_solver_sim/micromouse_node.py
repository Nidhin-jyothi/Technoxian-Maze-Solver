#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
import math

from .utils import quaternion_to_yaw, normalize_angle, get_avg_range
from .mapping import Mapping, UNKNOWN, OPEN, WALL, VISITED
from .motion_control import MotionController

CELL_SIZE = 0.192
class MicromouseNode(Node):
    def __init__(self):
        super().__init__('micromouse_node')
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.latest_scan = None
        self.latest_odom = None

        self.mapping = Mapping(map_size=16, wall_thresh_go=0.20)
        self.motion = MotionController()

        self.state = "DECIDING"
        self.target_yaw = None
        self.move_start_xy = None

        self.last_cell = None

        self.initial_pos = None
        self.have_initial = False

    def scan_callback(self, msg):
        self.latest_scan = msg

    def odom_callback(self, msg):
        self.latest_odom = msg
        if not self.have_initial:
            # Set the world origin at first odom
            self.initial_pos = msg.pose.pose.position
            self.have_initial = True

    def world_to_cell(self, x, y):
        # Convert world position (relative to initial) into grid indices
        gx = int(x / CELL_SIZE + self.mapping.map_size / 2)
        gy = int(y / CELL_SIZE + self.mapping.map_size / 2)
        gx = max(0, min(gx, self.mapping.map_size - 1))
        gy = max(0, min(gy, self.mapping.map_size - 1))
        return gx, gy

    def control_loop(self):
        if self.latest_scan is None or self.latest_odom is None or not self.have_initial:
            return

        pose = self.latest_odom.pose.pose
        yaw = quaternion_to_yaw(pose.orientation)

        # Position relative to initial origin
        rx = pose.position.x - self.initial_pos.x
        ry = pose.position.y - self.initial_pos.y

        cell_x, cell_y = self.world_to_cell(rx, ry)

        # Sensor windows are 20° centered at 0, ±pi/2
        scan = self.latest_scan
        front = get_avg_range(scan, 0.0, 20.0)
        left  = get_avg_range(scan, math.pi/2.0, 20.0)
        right = get_avg_range(scan, -math.pi/2.0, 20.0)

        # Update map and run flood fill (mapping does flood fill internally)
        self.mapping.update_map(cell_x, cell_y, front, left, right, yaw)

        twist = Twist()

        if self.state == "DECIDING":
            current_cost = self.mapping.cost_map[cell_y][cell_x]
            if current_cost == 0:
                self.get_logger().info("Goal reached. Stopping.")
                self.state = "STOPPED"
                self.cmd_pub.publish(Twist())
                return

            best = self.choose_best_neighbor(cell_x, cell_y, yaw, current_cost)
            if best is None:
                self.get_logger().warn("No valid lower-cost neighbor found. Stopping.")
                self.state = "STOPPED"
                self.cmd_pub.publish(Twist())
                return

            self.target_yaw = best["target_yaw"]
            self.state = "TURNING"

        elif self.state == "TURNING":
            twist, done = self.motion.turn_control(self.target_yaw, yaw)
            if done:
                self.state = "MOVING_FORWARD"
                self.move_start_xy = (pose.position.x, pose.position.y)

        elif self.state == "MOVING_FORWARD":
            if front < 0.038:  
                twist = Twist()
                self.state = "DECIDING"
                return

            dist = 0.0
            if self.move_start_xy is not None:
                dx = pose.position.x - self.move_start_xy[0]
                dy = pose.position.y - self.move_start_xy[1]
                dist = math.sqrt(dx*dx + dy*dy)

            if dist >= CELL_SIZE * 0.95:
                twist = Twist()
                self.state = "DECIDING"
            else:
                twist.linear.x = self.motion.forward_speed
                yaw_err = normalize_angle(self.target_yaw - yaw)
                twist.angular.z = self.motion.yaw_kp * yaw_err

        elif self.state == "STOPPED":
            twist = Twist()

        self.cmd_pub.publish(twist)

    def choose_best_neighbor(self, cell_x, cell_y, yaw, current_cost):
        # moves: (dx, dy, target_yaw)
        # Cardinal yaws: North=+pi/2, East=0, South=-pi/2, West=pi
        moves = [
            (0, 1,  math.pi/2),   # North
            (1, 0,  0.0),         # East
            (0, -1, -math.pi/2),  # South
            (-1, 0, math.pi),     # West
        ]

        best = None
        best_cost = current_cost

        for dx, dy, tgt_yaw in moves:
            nx, ny = cell_x + dx, cell_y + dy
            if 0 <= nx < self.mapping.map_size and 0 <= ny < self.mapping.map_size:
                neighbor_state = self.mapping.map[ny][nx]
                # In cell-based map, WALL cell is blocked; UNKNOWN/OPEN are allowed during exploration
                if neighbor_state == WALL:
                    continue

                ncost = self.mapping.cost_map[ny][nx]
                if ncost != -1 and ncost < best_cost:
                    best_cost = ncost
                    best = {"target_yaw": tgt_yaw}

        return best
    

def main(args=None):
    rclpy.init(args=args)
    node = MicromouseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
     main()    
