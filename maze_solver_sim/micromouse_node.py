#!/usr/bin/env

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

class MicromouseNode(Node):
    def __init__(self):
        super().__init__('micromouse_node')


        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            'cmd_vel',
            10
        )

        self.timer = self.create_timer(0.5, self.move)

        self.get_logger().info('MicromouseNode started')


        self.latest_scan = None
        self.latest_odom = None

    def scan_callback(self, msg):
        self.latest_scan = msg

    def odom_callback(self, msg):
        self.latest_odom = msg

    def move(self):
        twist = Twist()

        twist.linear.x = 0.05
        twist.angular.z = 0.0

        self.cmd_pub.publish(twist)
        self.get_logger().info('Published test cmd_vel')

def main(args=None):
    rclpy.init(args=args)
    node = MicromouseNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()                        