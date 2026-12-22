#!/usr/bin/env python3
"""Publish a display-only copy of measured positions with fitted joint zeros."""

from math import radians

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


class MirrorPositions(Node):
    def __init__(self):
        super().__init__('mirror_positions')
        self.offsets = {
            name: radians(self.declare_parameter(name + '_deg', 0.0).value)
            for name in ('shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex')
        }
        self.publisher = self.create_publisher(JointState, 'mirror/joint_states', 5)
        self.create_subscription(JointState, 'joint_states', self.forward,
                                 qos_profile_sensor_data)

    def forward(self, msg):
        if len(msg.position) != len(msg.name) or not self.offsets.keys() <= set(msg.name):
            self.get_logger().warning('Skipping incomplete arm feedback', once=True)
            return
        # rclpy delivers a private message. Preserve its timestamp and all other fields.
        for index, name in enumerate(msg.name):
            msg.position[index] += self.offsets.get(name, 0.0)
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = MirrorPositions()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
