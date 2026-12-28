#!/usr/bin/env python3
"""Publish neutral joints only for the explicitly static sensor inspection mode."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
class StaticJoints(Node):
    def __init__(self):
        super().__init__('static_sensor_test_joint_states')
        self.declare_parameter('joint_names', ['unused'])
        self.pub=self.create_publisher(JointState,'/joint_states',10)
        self.create_timer(.05,self.publish)
    def publish(self):
        m=JointState();m.header.stamp=self.get_clock().now().to_msg()
        m.name=self.get_parameter('joint_names').value;m.position=[0.0]*len(m.name)
        self.pub.publish(m)
rclpy.init();n=StaticJoints()
try:rclpy.spin(n)
finally:n.destroy_node();rclpy.shutdown()
