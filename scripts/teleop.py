#!/usr/bin/env python3
"""Keyboard teleoperation for the vehicle."""
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

LIN_VEL_STEP_SIZE = 1.0  # rad/s per key press
ANG_VEL_STEP_SIZE = 0.1  # rad per key press
MAX_WHEEL_SPEED = 20.0  # rad/s
MAX_STEER_ANGLE = 0.785  # rad
WHEEL_FORWARD_SIGN = -1.0  # the rear wheel axes point along -Y of base_link

MENU = """
Control Your Car!
---------------------------
  w : forward    s : reverse
  a : left       d : right
  q : force stop
  Esc or Ctrl+C : quit
"""


def clamp(value, limit):
    return max(-limit, min(limit, value))


class KeyboardControlNode(Node):
    def __init__(self):
        super().__init__('keyboard_control_node')
        self.joint_position_pub = self.create_publisher(
            Float64MultiArray, '/position_controller/commands', 10)
        self.wheel_velocities_pub = self.create_publisher(
            Float64MultiArray, '/velocity_controller/commands', 10)
        self.linear_vel = 0.0
        self.steer_angle = 0.0

    def publish_commands(self):
        wheel_speed = WHEEL_FORWARD_SIGN * self.linear_vel
        self.wheel_velocities_pub.publish(
            Float64MultiArray(data=[wheel_speed, wheel_speed]))
        self.joint_position_pub.publish(
            Float64MultiArray(data=[self.steer_angle, self.steer_angle]))

    def handle_key(self, key):
        if key == 'w':
            self.linear_vel += LIN_VEL_STEP_SIZE
        elif key == 's':
            self.linear_vel -= LIN_VEL_STEP_SIZE
        elif key == 'a':
            self.steer_angle += ANG_VEL_STEP_SIZE
        elif key == 'd':
            self.steer_angle -= ANG_VEL_STEP_SIZE
        elif key == 'q':
            self.linear_vel = 0.0
            self.steer_angle = 0.0
        else:
            return
        self.linear_vel = clamp(self.linear_vel, MAX_WHEEL_SPEED)
        self.steer_angle = clamp(self.steer_angle, MAX_STEER_ANGLE)
        print(f'Wheel speed {self.linear_vel:+.1f} rad/s   '
              f'Steer angle {self.steer_angle:+.2f} rad', flush=True)

    def warn_if_no_controllers(self):
        for _ in range(50):
            if (self.wheel_velocities_pub.get_subscription_count() > 0
                    and self.joint_position_pub.get_subscription_count() > 0):
                return
            time.sleep(0.1)
        print('WARNING: no controllers found. Is the simulation running, '
              'and is ROS_DOMAIN_ID=67 set in this terminal?', flush=True)

    def run_keyboard_control(self):
        print(MENU, flush=True)
        self.warn_if_no_controllers()
        fd = sys.stdin.fileno()
        original = termios.tcgetattr(fd)
        try:
            # Single-key input, with Ctrl+C delivered as a key so the stop
            # command below is sent before ROS shuts down.
            tty.setcbreak(fd)
            attrs = termios.tcgetattr(fd)
            attrs[3] &= ~termios.ISIG
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            while rclpy.ok():
                ready, _, _ = select.select([sys.stdin], [], [], 0.1)
                if ready:
                    key = sys.stdin.read(1)
                    if key in ('\x1b', '\x03'):
                        break
                    self.handle_key(key)
                self.publish_commands()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, original)
            self.linear_vel = 0.0
            self.steer_angle = 0.0
            self.publish_commands()


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardControlNode()
    node.run_keyboard_control()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
