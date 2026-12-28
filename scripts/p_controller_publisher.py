#!/usr/bin/env python3
"""Proportional controller that drives the vehicle from (0,0) to (20,20)."""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64MultiArray

GOAL_X = 20.0  # m
GOAL_Y = 20.0  # m
KP_DISTANCE = 2.0  # (rad/s of wheel speed) per m of distance error
KP_HEADING = 1.0  # (rad of steering) per rad of heading error
MAX_WHEEL_SPEED = 10.0  # rad/s
MAX_STEER_ANGLE = 0.5  # rad
GOAL_TOLERANCE = 0.25  # m
WHEEL_FORWARD_SIGN = -1.0  # the rear wheel axes point along -Y of base_link


def clamp(value, limit):
    return max(-limit, min(limit, value))


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class PControllerPublisher(Node):
    def __init__(self):
        super().__init__('p_controller_publisher')
        self.velocity_pub = self.create_publisher(
            Float64MultiArray, '/velocity_controller/commands', 10)
        self.steering_pub = self.create_publisher(
            Float64MultiArray, '/position_controller/commands', 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.pose = None
        self.arrived = False
        self.tick = 0
        self.create_timer(0.1, self.control_step)
        self.get_logger().info(
            f'Waiting for /odom, goal is ({GOAL_X:.0f}, {GOAL_Y:.0f})')

    def odom_callback(self, msg):
        pose = msg.pose.pose
        self.pose = (pose.position.x, pose.position.y,
                     yaw_from_quaternion(pose.orientation))

    def publish_commands(self, wheel_speed, steer_angle):
        wheel_command = WHEEL_FORWARD_SIGN * wheel_speed
        self.velocity_pub.publish(
            Float64MultiArray(data=[wheel_command, wheel_command]))
        self.steering_pub.publish(
            Float64MultiArray(data=[steer_angle, steer_angle]))

    def control_step(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        distance_error = math.hypot(GOAL_X - x, GOAL_Y - y)
        if self.arrived or distance_error < GOAL_TOLERANCE:
            if not self.arrived:
                self.get_logger().info(
                    f'Goal reached at ({x:.2f}, {y:.2f}), '
                    f'{distance_error:.2f} m from the goal. Stopping.')
            self.arrived = True
            self.publish_commands(0.0, 0.0)
            return

        heading_error = wrap_angle(math.atan2(GOAL_Y - y, GOAL_X - x) - yaw)
        wheel_speed = min(KP_DISTANCE * distance_error, MAX_WHEEL_SPEED)
        steer_angle = clamp(KP_HEADING * heading_error, MAX_STEER_ANGLE)
        self.publish_commands(wheel_speed, steer_angle)

        self.tick += 1
        if self.tick % 10 == 0:
            self.get_logger().info(
                f'Publishing: wheel speed {wheel_speed:.2f} rad/s, '
                f'steering {steer_angle:+.3f} rad | '
                f'distance error {distance_error:.2f} m, '
                f'heading error {math.degrees(heading_error):+.1f} deg')


def main(args=None):
    # Ctrl+C is handled here so the stop command is sent before ROS shuts down.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = PControllerPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.publish_commands(0.0, 0.0)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
