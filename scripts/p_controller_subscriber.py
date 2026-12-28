#!/usr/bin/env python3
"""Prints the P-controller's commands and the vehicle pose, and saves the pose to a CSV file."""
import csv

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

POSE_LOG = 'pose_log.csv'


class PControllerSubscriber(Node):
    def __init__(self):
        super().__init__('p_controller_subscriber')
        self.wheel_command = None
        self.steering_command = None
        self.pose = None
        self.log_file = open(POSE_LOG, 'w', newline='')
        self.log = csv.writer(self.log_file)
        self.log.writerow(['time', 'x', 'y'])
        self.create_subscription(
            Float64MultiArray, '/velocity_controller/commands',
            self.velocity_callback, 10)
        self.create_subscription(
            Float64MultiArray, '/position_controller/commands',
            self.steering_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_timer(1.0, self.print_latest)

    def velocity_callback(self, msg):
        self.wheel_command = list(msg.data)

    def steering_callback(self, msg):
        self.steering_command = list(msg.data)

    def odom_callback(self, msg):
        self.pose = msg.pose.pose.position
        stamp = msg.header.stamp
        self.log.writerow([stamp.sec + stamp.nanosec * 1e-9, self.pose.x, self.pose.y])
        self.log_file.flush()

    def print_latest(self):
        if self.pose is None or self.wheel_command is None:
            self.get_logger().info('Waiting for /odom and the commands...')
            return
        self.get_logger().info(
            f'Subscribed: wheel commands {self.wheel_command}, '
            f'steering commands {self.steering_command} | '
            f'pose x={self.pose.x:.2f} y={self.pose.y:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = PControllerSubscriber()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
