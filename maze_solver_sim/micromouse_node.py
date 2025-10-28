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
                self.get_logger().warn("No valid neighbor found. Rotating to rescan.")
                # small rotate-in-place to break ties / rescan
                twist = Twist()
                twist.angular.z = 0.5
                self.cmd_pub.publish(twist)
                return

            self.target_yaw = best["target_yaw"]
            self.state = "TURNING"

        elif self.state == "TURNING":
            twist, done = self.motion.turn_control(self.target_yaw, yaw)
            if done:
                self.state = "MOVING_FORWARD"
                self.move_start_xy = (pose.position.x, pose.position.y)

        elif self.state == "MOVING_FORWARD":
            if front < 0.06:
                self.get_logger().warn("Wall detected in front. Stopping.")  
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
        """
        Priority system:
        1. Downhill moves (cost decreases toward goal)
        2. Unknown cells (exploration)
        3. Same/higher cost OPEN cells (escape pockets)
        4. VISITED cells (backtrack only as last resort)
        
        NEVER consider WALL cells.
        """
        moves = [
            (0, 1,  math.pi/2),   # North
            (1, 0,  0.0),         # East
            (0, -1, -math.pi/2),  # South
            (-1, 0, math.pi),     # West
        ]

        current_cost = self.mapping.cost_map[cell_y][cell_x]

        downhill = []
        unknowns = []
        flat_open = []
        visited_cells = []

        def turn_penalty(target_yaw):
            """Prefer forward, then ±90°, then 180°"""
            err = abs(normalize_angle(target_yaw - yaw))
            return err

        for dx, dy, tgt_yaw in moves:
            nx, ny = cell_x + dx, cell_y + dy
            
            # Bounds check
            if not (0 <= nx < self.mapping.map_size and 0 <= ny < self.mapping.map_size):
                continue

            state = self.mapping.map[ny][nx]
            
            # WALL is the ONLY cell type we completely skip
            if state == WALL:
                continue

            ncost = self.mapping.cost_map[ny][nx]
            tp = turn_penalty(tgt_yaw)
            item = (ncost, tp, {"target_yaw": tgt_yaw})

            # Categorize by COST FIRST, then by state
            # Priority: cost-based decisions override VISITED status
            
            if ncost != -1 and current_cost != -1 and ncost == current_cost - 1:
                # Strict downhill (toward goal) - ALWAYS take this, even if visited
                downhill.append(item)
            elif ncost == -1:
                # UNKNOWN or unreached by BFS - prioritize exploration
                unknowns.append(item)
            elif ncost != -1 and state != VISITED:
                # OPEN cells with same/higher cost (escape pockets)
                # Only add if NOT visited
                flat_open.append(item)
            elif state == VISITED:
                # VISITED cells are ONLY backtracking if no better option exists
                visited_cells.append(item)

        # Priority 1: Strict downhill moves (most efficient path)
        if downhill:
            downhill.sort(key=lambda t: (t[0], t[1]))
            self.get_logger().info(f"Choosing DOWNHILL neighbor (cost {downhill[0][0]})")
            return downhill[0][2]

        # Priority 2: Explore UNKNOWN cells (new areas)
        if unknowns:
            unknowns.sort(key=lambda t: t[1])  # smallest turn first
            self.get_logger().info("Choosing UNKNOWN cell for exploration")
            return unknowns[0][2]

        # Priority 3: Same/higher cost OPEN cells (escape local minima)
        if flat_open:
            flat_open.sort(key=lambda t: (t[0], t[1]))
            self.get_logger().info(f"Choosing FLAT/OPEN neighbor (cost {flat_open[0][0]})")
            return flat_open[0][2]

        # Priority 4: Backtrack through VISITED cells (last resort)
        if visited_cells:
            visited_cells.sort(key=lambda t: (t[0], t[1]))
            self.get_logger().info(f"⚠ BACKTRACKING through visited cell (cost {visited_cells[0][0]})")
            return visited_cells[0][2]

        # No valid moves at all (completely trapped)
        return None

    

def main(args=None):
    rclpy.init(args=args)
    node = MicromouseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
     main()    
